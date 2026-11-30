"""Run registry: native runs (<data-dir>/runs/<run_id>) and imported read-only result dirs (--extra-results name=path).

An imported result dir is NEVER written: its derived data (viewer_cache, exports, measurements.json, run.json overlay) live in
<data-dir>/imported/<name>/ (`meta` dir).  For native runs `dir == meta`.
"""
from __future__ import annotations

import json
import os
import re
import shutil
import threading
import time
import uuid
from pathlib import Path

from . import plyio

ID_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,127}$")
FILE_WHITELIST = {"map.ply", "map.pcd", "mesh.ply", "mesh_clean.ply", "trajectory.csv", "trajectory.tum", "mapping_report.json",
                  "fuse_report.json", "mesh_quality.json", "map.glb", "viewer.html", "run.json", "job.log", "pipeline_params.json"}
FIG_RE = re.compile(r"^figures/[A-Za-z0-9_.-]+\.(png|jpg|svg)$")
LOD_RE = re.compile(r"^mesh_lod[0-9]+\.ply$")


def valid_id(s) -> bool:
    return isinstance(s, str) and bool(ID_RE.match(s)) and ".." not in s


def atomic_json(path: Path, obj):
    tmp = path.with_name(path.name + f".tmp{os.getpid()}_{threading.get_ident()}")
    tmp.write_text(json.dumps(obj, indent=1, ensure_ascii=False, default=str))
    os.replace(tmp, path)


def fusion_badge(fp: dict | None) -> dict | None:
    """Compact fusion_path for run lists: {path, voxel_m, gpu_peak_mib, badge:"blocks · 10 mm · 3.4 GB"}."""
    if not fp:
        return None
    act, dec = fp.get("actual") or {}, fp.get("decision") or {}
    path = act.get("path") or dec.get("path"); vox = act.get("voxel_m") or (fp.get("requested") or {}).get("voxel_m")
    gpu = act.get("gpu_peak_mib")
    parts = [path or "?"]
    if vox: parts.append(f"{vox * 1000:g} mm")
    if gpu: parts.append(f"{gpu / 1024:.1f} GB")
    return {"path": path, "voxel_m": vox, "gpu_peak_mib": gpu, "badge": " · ".join(parts)}


class Run:
    def __init__(self, run_id, dir: Path, meta: Path, readonly: bool):
        self.run_id, self.dir, self.meta, self.readonly = run_id, Path(dir), Path(meta), readonly

    @property
    def cache_dir(self) -> Path: return self.meta / "viewer_cache"

    def file(self, name: str) -> Path | None:
        """Resolve a whitelisted artifact name inside the run dir (path traversal safe)."""
        if not (name in FILE_WHITELIST or FIG_RE.match(name) or LOD_RE.match(name)):
            return None
        p = (self.dir / name)
        try:
            p.resolve().relative_to(self.dir.resolve())
        except ValueError:
            return None
        if name == "run.json" and self.readonly:
            p = self.meta / "run.json"
        return p if p.is_file() else None


class RunStore:
    def __init__(self, data_dir: Path, extras: dict[str, Path] | None = None):
        self.data_dir = Path(data_dir)
        self.runs_dir = self.data_dir / "runs"; self.runs_dir.mkdir(parents=True, exist_ok=True)
        self.imp_dir = self.data_dir / "imported"
        self.cache_root = self.data_dir / "cache"; self.cache_root.mkdir(parents=True, exist_ok=True)
        self.extras: dict[str, Path] = {}
        self._lock = threading.RLock()
        self._sum_cache: dict[str, tuple] = {}
        for name, p in (extras or {}).items():
            self.add_extra(name, p)

    # ---------------------------------------------------------------- registry
    def add_extra(self, name: str, path: Path):
        if not valid_id(name):
            raise ValueError(f"invalid run name {name!r}")
        path = Path(path).expanduser().resolve()
        if not path.is_dir():
            raise ValueError(f"extra result dir not found: {path}")
        if (self.runs_dir / name).exists():
            name = "ext_" + name
        self.extras[name] = path

    def get(self, run_id: str) -> Run | None:
        if not valid_id(run_id):
            return None
        if run_id in self.extras:
            meta = self.imp_dir / run_id; meta.mkdir(parents=True, exist_ok=True)
            return Run(run_id, self.extras[run_id], meta, True)
        d = self.runs_dir / run_id
        return Run(run_id, d, d, False) if d.is_dir() else None

    def dir_of(self, run_id: str) -> Path | None:
        r = self.get(run_id)
        return r.dir if r and not r.readonly else (r.meta if r else None)

    def all_ids(self) -> list[str]:
        ids = [p.name for p in self.runs_dir.iterdir() if p.is_dir() and valid_id(p.name)]
        return sorted(ids, reverse=True) + list(self.extras)

    def new_run_id(self, dataset: str, tag: str | None) -> str:
        base = f"{dataset}__{time.strftime('%Y%m%d_%H%M%S')}" + (f"__{tag}" if tag else "")
        rid, n = base, 1
        while (self.runs_dir / rid).exists() or rid in self.extras:
            n += 1; rid = f"{base}-{n}"
        return rid

    def cache_dir(self, dataset: str) -> Path:
        d = self.cache_root / dataset
        return d

    # ---------------------------------------------------------------- run.json
    def read_run_json(self, run: Run) -> dict:
        p = (run.meta if run.readonly else run.dir) / "run.json"
        if p.exists():
            try:
                return json.loads(p.read_text())
            except Exception:
                pass
        if run.readonly or (run.dir / "mapping_report.json").exists():       # legacy / imported: synthesise
            rep = self.read_report(run)
            ts = (run.dir / "mapping_report.json")
            created = time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(ts.stat().st_mtime)) if ts.exists() else None
            return {"run_id": run.run_id, "dataset_id": rep.get("session_id") or run.run_id, "params": {"voxel": rep.get("voxel_m"), "route": rep.get("route")},
                    "state": "done" if ts.exists() else "unknown", "created": created, "finished": created, "job_id": None, "versions": {},
                    "imported": run.readonly, "source_dir": str(run.dir) if run.readonly else None}
        return {"run_id": run.run_id, "dataset_id": run.run_id.split("__")[0], "state": "failed", "error": "missing run.json"}

    def update_run_json(self, _rid: str, **kw) -> dict:
        run_id = _rid
        with self._lock:
            run = self.get(run_id)
            if run is None or run.readonly:
                raise KeyError(run_id)
            cur = self.read_run_json(run); cur.update(kw)
            atomic_json(run.dir / "run.json", cur)
            self._sum_cache.pop(run_id, None)
            return cur

    def read_report(self, run: Run) -> dict:
        p = run.dir / "mapping_report.json"
        try:
            return json.loads(p.read_text()) if p.exists() else {}
        except Exception:
            return {}

    # ---------------------------------------------------------------- summaries
    def summary(self, run_id: str) -> dict | None:
        run = self.get(run_id)
        if run is None:
            return None
        rj = self.read_run_json(run)
        key = tuple((run.dir / n).stat().st_mtime_ns if (run.dir / n).exists() else 0 for n in ("run.json", "mapping_report.json", "map.ply", "mesh.ply", "mesh_clean.ply", "mesh_quality.json"))
        c = self._sum_cache.get(run_id)
        if c and c[0] == key and rj.get("state") == c[1].get("state"):
            return c[1]
        rep = self.read_report(run)
        fu = rep.get("fusion") or {}
        s = rj.get("summary") or {}
        points = s.get("points", fu.get("points"))
        tris = s.get("triangles", fu.get("mesh_triangles"))
        mp = run.dir / "map.ply"; mm = run.dir / "mesh.ply"
        try:
            if points is None and mp.exists(): points = plyio.counts(mp)["vertices"]
            if tris is None and mm.exists(): tris = plyio.counts(mm)["faces"]
        except Exception:
            pass
        layers = [n for n, ok in (("points", mp.exists()), ("mesh", mm.exists()), ("trajectory", (run.dir / "trajectory.csv").exists())) if ok]
        fp = rep.get("fusion_path") or None
        out = {"run_id": run_id, "dataset_id": rj.get("dataset_id"), "created": rj.get("created"), "state": rj.get("state"),
               "viewable": rj.get("state") in ("core_done", "done") and (mp.exists() or mm.exists()), "mode": (rj.get("params") or {}).get("mode"),
               "post_state": (rj.get("post") or {}).get("state") or ("done" if (run.dir / "mesh_quality.json").exists() else "none"),
               "post_job_id": (rj.get("post") or {}).get("job_id"), "fusion_path": fusion_badge(fp),
               "points": points, "triangles": tris, "voxel_m": fu.get("voxel_used") or rep.get("voxel_m") or (rj.get("params") or {}).get("voxel"),
               "layers": layers, "has_mesh_clean": (run.dir / "mesh_clean.ply").exists(), "imported": run.readonly,
               "tag": rj.get("tag"), "job_id": rj.get("job_id"), "error": rj.get("error")}
        self._sum_cache[run_id] = (key, out)
        return out

    def list(self) -> list[dict]:
        out = [self.summary(i) for i in self.all_ids()]
        out = [o for o in out if o]
        out.sort(key=lambda o: (o["created"] or ""), reverse=True)
        return out

    def runs_of_dataset(self, dataset: str) -> list[str]:
        return [s["run_id"] for s in self.list() if s["dataset_id"] == dataset]

    def delete(self, run_id: str):
        run = self.get(run_id)
        if run is None:
            raise KeyError(run_id)
        if run.readonly:
            raise PermissionError("imported read-only result: only its derived cache can be dropped (use --extra-results to unregister)")
        rd = run.dir.resolve()
        assert rd.parent == self.runs_dir.resolve(), "refusing to delete outside runs dir"
        with self._lock:
            shutil.rmtree(rd)
            self._sum_cache.pop(run_id, None)

    def mark_interrupted(self) -> list[str]:
        """Server start: queued/running runs of a previous server become failed:interrupted."""
        hit = []
        for rid in self.all_ids():
            run = self.get(rid)
            if run is None or run.readonly:
                continue
            rj = self.read_run_json(run)
            post = rj.get("post") or {}
            if post.get("state") in ("queued", "running"):          # POST job of a previous server: run stays viewable with original variants
                self._kill_orphan(post.get("pid"), run)
                post.update({"state": "failed", "error": "interrupted", "finished": time.strftime("%Y-%m-%dT%H:%M:%S"),
                             "failure": {"stage": post.get("stage"), "message": "interrupted", "last_lines": [], "code": "interrupted",
                                         "suggestion": "服务器重启时后处理被中断：在运行详情里重新点击“后处理”。"}})
                for st in post.get("stages", []):
                    if st.get("state") == "running": st["state"] = "failed"
                rj["post"] = post; atomic_json(run.dir / "run.json", rj); hit.append(rid)
            if rj.get("state") in ("queued", "running"):
                pid = rj.get("pid")
                self._kill_orphan(pid, run)
                rj.update({"state": "failed", "error": "interrupted", "finished": time.strftime("%Y-%m-%dT%H:%M:%S"),
                           "failure": {"stage": next((x.get("name") for x in rj.get("stages", []) if x.get("state") == "running"), rj.get("stage")),
                                       "message": "interrupted", "last_lines": [], "code": "interrupted",
                                       "suggestion": "服务器重启或任务被中断：重新提交（缓存保留，重跑会很快）。"}})
                for st in rj.get("stages", []):
                    if st.get("state") in ("running", "pending"):
                        st["state"] = "failed" if st["state"] == "running" else "pending"
                atomic_json(run.dir / "run.json", rj); hit.append(rid)
        return hit

    @staticmethod
    def _kill_orphan(pid, run: Run):
        import signal
        if not pid:
            return
        try:
            cmd = Path(f"/proc/{int(pid)}/cmdline").read_bytes().decode(errors="replace")
            if "insight_mapping.p15.pipeline" in cmd or "p15_gpu.lock" in cmd:
                os.killpg(os.getpgid(int(pid)), signal.SIGKILL)
        except Exception:
            pass

    # ---------------------------------------------------------------- measurements
    def _mpath(self, run: Run) -> Path: return run.meta / "measurements.json"

    def measurements(self, run_id: str) -> list[dict]:
        run = self.get(run_id)
        p = self._mpath(run)
        try:
            return json.loads(p.read_text()) if p.exists() else []
        except Exception:
            return []

    def _save_m(self, run: Run, items):
        run.meta.mkdir(parents=True, exist_ok=True)
        atomic_json(self._mpath(run), items)

    def add_measurement(self, run_id, a, b, label="", layer=None, extra: dict | None = None) -> dict:
        """a,b = the points the distance is computed from (refined original-geometry points when picked exactly);
        extra = a_input, b_input, pick_source, pick_error_bound_m, a_pick, b_pick (see docs: measurement fields)."""
        import math
        with self._lock:
            run = self.get(run_id); items = self.measurements(run_id)
            m = {"id": uuid.uuid4().hex[:8], "a": [float(x) for x in a], "b": [float(x) for x in b],
                 "distance_m": float(math.dist(a, b)), "label": label or f"M{len(items) + 1}", "created": time.strftime("%Y-%m-%dT%H:%M:%S"),
                 "layer": layer, "run_id": run_id, "reference_m": None, "reference_source": None,
                 "a_input": [float(x) for x in a], "b_input": [float(x) for x in b], "pick_source": "lod_unrefined", "pick_error_bound_m": None,
                 "a_pick": None, "b_pick": None}
            if extra: m.update(extra)
            items.append(m); self._save_m(run, items)
            return m

    def patch_measurement(self, run_id, mid, patch: dict) -> dict | None:
        with self._lock:
            run = self.get(run_id); items = self.measurements(run_id)
            for m in items:
                if m["id"] == mid:
                    m.update(patch)
                    if "a" in patch or "b" in patch:
                        import math
                        m["distance_m"] = float(math.dist(m["a"], m["b"]))
                    ref = m.get("reference_m")
                    m["error_m"] = (m["distance_m"] - ref) if ref else None
                    m["scale_ratio"] = (m["distance_m"] / ref) if ref else None
                    self._save_m(run, items); return m
        return None

    def delete_measurement(self, run_id, mid) -> bool:
        with self._lock:
            run = self.get(run_id); items = self.measurements(run_id)
            n = [m for m in items if m["id"] != mid]
            if len(n) == len(items): return False
            self._save_m(run, n); return True
