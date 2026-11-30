"""P1.5 reconstruction console server (Flask).  See docs/P15_CONSOLE.md.

    cd mapping && .venv/bin/python -m insight_mapping.p15.server [--host 127.0.0.1] [--port 8765]
                    [--sessions-root ~/motion_datasets/mapping/sessions] [--data-dir work/console]
                    [--extra-results name=path ...]
"""
from __future__ import annotations

import argparse
import json
import math
import queue
import re
import threading
import time
from pathlib import Path
from urllib.parse import urlparse

import numpy as np
from flask import Flask, Response, abort, jsonify, request, send_file, send_from_directory
from flask.json.provider import DefaultJSONProvider

from . import appinfo, assets, exports, params as P, pick
from .datasets import Datasets
from .logbus import LogBus
from .monitor import Monitor
from .runs import RunStore, valid_id

MAPPING_ROOT = Path(__file__).resolve().parents[2]
WEB_DIR = Path(__file__).resolve().parent / "web"
LOOPBACK = {"127.0.0.1", "localhost", "::1", "[::1]"}


def _clean(o):
    if isinstance(o, dict):
        return {str(k): _clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_clean(v) for v in o]
    if isinstance(o, float):
        return o if math.isfinite(o) else None
    if isinstance(o, np.generic):
        return _clean(o.item())
    if isinstance(o, np.ndarray):
        return _clean(o.tolist())
    return o


class Provider(DefaultJSONProvider):
    sort_keys = False
    ensure_ascii = False

    def dumps(self, obj, **kw):
        kw.setdefault("separators", (",", ":"))
        return super().dumps(_clean(obj), **kw)


class Config:
    def __init__(self, data_dir, sessions_root, extra_results=None, host="127.0.0.1", port=8765, start_threads=True, pipeline_cmd=None, gpu_lock="job"):
        self.data_dir = Path(data_dir).expanduser().resolve()
        self.sessions_root = Path(sessions_root).expanduser()
        self.extra_results = {k: Path(v) for k, v in (extra_results or {}).items()}
        self.host, self.port, self.start_threads = host, port, start_threads
        self.pipeline_cmd = pipeline_cmd        # test hook: argv prefix replacing `python -m insight_mapping.p15.pipeline`
        self.gpu_lock = gpu_lock


def create_app(cfg: Config) -> Flask:
    app = Flask(__name__, static_folder=None)
    app.json = Provider(app)
    app.config["MAX_CONTENT_LENGTH"] = 2 * 1024 * 1024
    cfg.data_dir.mkdir(parents=True, exist_ok=True)
    store = RunStore(cfg.data_dir, cfg.extra_results)
    bus = LogBus(cfg.data_dir / "server.log", run_dir_of=store.dir_of)
    ds = Datasets(cfg.sessions_root, store)
    mon = Monitor(cfg.data_dir, bus)
    astore = assets.AssetStore()
    scenes = pick.SceneStore()
    assets.BOUNDS_HOOK = lambda rd, cd: pick.ensure_bounds_async(scenes, Path(rd).name, rd, cd)
    app.store, app.bus, app.ds, app.monitor, app.cfg = store, bus, ds, mon, cfg
    app.jm = None
    interrupted = store.mark_interrupted()
    for r in interrupted:
        bus.warn("server", f"run {r} was interrupted by a server restart (marked failed:interrupted)", run=r)
    try:
        from .jobs import JobManager
        app.jm = JobManager(cfg, store, bus, mon)
    except ImportError:
        bus.warn("server", "jobs module not available: job API disabled")
    bus.info("server", f"console started: data-dir {cfg.data_dir}, sessions {cfg.sessions_root}, imported runs {list(store.extras)}")
    if cfg.start_threads:
        mon.start()

    # ------------------------------------------------------------------ helpers
    def err(msg, code=400, **extra):
        return jsonify({"error": msg, **extra}), code

    def get_run(rid):
        r = store.get(rid)
        if r is None:
            abort(err_response(f"unknown run {rid!r}", 404))
        return r

    def err_response(msg, code, **extra):
        resp = jsonify({"error": msg, **extra}); resp.status_code = code
        return resp

    @app.errorhandler(404)
    def _404(e):
        return err("not found", 404) if request.path.startswith("/api") else (str(e), 404)

    @app.errorhandler(405)
    def _405(e): return err("method not allowed", 405)

    @app.errorhandler(413)
    def _413(e): return err("request body too large", 413)

    @app.errorhandler(Exception)
    def _500(e):
        from werkzeug.exceptions import HTTPException
        if isinstance(e, HTTPException):
            return err(e.description, e.code or 500) if request.path.startswith("/api") else e
        import traceback
        bus.error("server", f"{request.method} {request.path}: {type(e).__name__}: {e}\n{traceback.format_exc()[-1500:]}", persist=True)
        return err(f"{type(e).__name__}: {e}", 500)

    @app.before_request
    def _guard():
        if cfg.host in LOOPBACK or cfg.host == "127.0.0.1":
            h = request.host.rsplit(":", 1)[0] if not request.host.startswith("[") else request.host.rsplit("]:", 1)[0] + "]"
            if h not in LOOPBACK:
                return err("forbidden host header", 403)
        if request.method in ("POST", "PATCH", "DELETE", "PUT"):
            o = request.headers.get("Origin")
            if o and urlparse(o).netloc != request.host:
                return err("cross-origin request refused", 403)

    @app.after_request
    def _hdr(resp):
        resp.headers.setdefault("X-Content-Type-Options", "nosniff")
        if request.path.startswith("/api") and "Cache-Control" not in resp.headers:
            resp.headers["Cache-Control"] = "no-store"
        return resp

    def body():
        d = request.get_json(silent=True)
        return d if isinstance(d, dict) else {}

    def send(path: Path, name=None, mimetype=None, attach=False, cache="no-cache"):
        resp = send_file(path, mimetype=mimetype or "application/octet-stream", as_attachment=attach, download_name=name, conditional=True,
                         etag=True, max_age=0)
        resp.headers["Cache-Control"] = cache
        resp.headers["Accept-Ranges"] = "bytes"
        return resp

    # ------------------------------------------------------------------ static
    @app.get("/")
    def index():
        f = WEB_DIR / "index.html"
        if f.exists():
            return send_from_directory(WEB_DIR, "index.html", max_age=0)
        return Response("<h3>P1.5 console API is running</h3><p>UI (web/index.html) not installed yet.</p><p><a href='/api/datasets'>/api/datasets</a></p>", mimetype="text/html")

    @app.get("/static/<path:name>")
    def static_files(name):
        return send_from_directory(WEB_DIR, name, max_age=0)

    # ------------------------------------------------------------------ datasets / params
    @app.get("/api/datasets")
    def api_datasets(): return jsonify(ds.list())

    @app.get("/api/datasets/<did>")
    def api_dataset(did):
        d = ds.detail(did)
        return jsonify(d) if d else err(f"unknown dataset {did!r}", 404)

    @app.get("/api/params/schema")
    def api_schema():
        if request.args.get("format") == "list":            # legacy P1.5 shape
            return jsonify(P.schema())
        return jsonify(P.schema_doc())

    # ------------------------------------------------------------------ jobs
    def need_jm():
        if app.jm is None:
            abort(err_response("job manager unavailable", 503))
        return app.jm

    @app.post("/api/jobs")
    def api_job_create():
        jm = need_jm(); d = body()
        did = d.get("dataset")
        if not isinstance(did, str) or ds.path(did) is None:
            return err(f"unknown dataset {did!r}", 400)
        tag = d.get("tag")
        if tag is not None and not (isinstance(tag, str) and re.fullmatch(r"[A-Za-z0-9._-]{1,40}", tag)):
            return err("tag must match [A-Za-z0-9._-]{1,40}", 400)
        try:
            prm = P.validate(d.get("params") or {})
        except P.ParamError as e:
            return err("invalid parameters: " + str(e), 400, errors=e.errors)
        return jsonify(jm.submit(did, prm, tag)), 201

    @app.get("/api/jobs")
    def api_jobs(): return jsonify(need_jm().list())

    @app.get("/api/jobs/<jid>")
    def api_job(jid):
        j = need_jm().get(jid, with_params=True) if valid_id(jid) else None
        return jsonify(j) if j else err("unknown job", 404)

    @app.post("/api/jobs/<jid>/cancel")
    def api_job_cancel(jid):
        if not valid_id(jid): return err("unknown job", 404)
        ok = need_jm().cancel(jid)
        return jsonify({"ok": True}) if ok else err("unknown job or not cancellable", 404)

    @app.post("/api/runs/<rid>/postprocess")
    def api_postprocess(rid):
        jm = need_jm(); run = get_run(rid)
        if run.readonly: return err("imported read-only runs cannot be post-processed", 403)
        d = body(); opts = d.get("options") or {}
        if not isinstance(opts, dict): return err("options must be an object", 400)
        try:
            return jsonify(jm.submit_post(rid, opts)), 201
        except PermissionError as e:
            return err(str(e), 409)
        except (ValueError, P.ParamError) as e:
            return err(str(e), 400, **({"errors": e.errors} if isinstance(e, P.ParamError) else {}))

    # ------------------------------------------------------------------ logs / events / resources
    @app.get("/api/logs")
    def api_logs():
        run = request.args.get("run", "*")
        if run != "*" and not valid_id(run): return err("bad run id", 400)
        try: since = int(request.args.get("since", 0))
        except ValueError: return err("since must be an integer", 400)
        return jsonify(bus.query(run, since, request.args.get("level"), request.args.get("q"), limit=int(request.args.get("limit", 5000))))

    @app.get("/api/events")
    def api_events():
        q = bus.subscribe()

        def gen():
            try:
                yield "retry: 3000\n\n"
                if app.jm:
                    for j in app.jm.list():
                        yield f"event: job\ndata: {app.json.dumps(j)}\n\n"
                yield f"event: resources\ndata: {app.json.dumps(mon.snapshot())}\n\n"
                last = time.time()
                while True:
                    try:
                        ev, data = q.get(timeout=5)
                        if ev == "resources":
                            data = {k: v for k, v in data.items() if k != "history"}
                        yield f"event: {ev}\ndata: {app.json.dumps(data)}\n\n"
                    except queue.Empty:
                        yield ": keepalive\n\n"
            finally:
                bus.unsubscribe(q)
        resp = Response(gen(), mimetype="text/event-stream")
        resp.headers["Cache-Control"] = "no-cache"; resp.headers["X-Accel-Buffering"] = "no"
        return resp

    @app.get("/api/resources")
    def api_resources(): return jsonify(mon.snapshot())

    # ------------------------------------------------------------------ runs
    @app.get("/api/runs")
    def api_runs(): return jsonify(store.list())

    def report_summary(run):
        rep = store.read_report(run)
        if not rep: return None
        out = {k: rep.get(k) for k in ("tool", "session_id", "route", "voxel_m", "timings_s", "peak_rss_mib", "accuracy_note")}
        out["verdict"] = (rep.get("input") or {}).get("verdict")
        t = rep.get("trajectory") or {}
        out["trajectory"] = {k: v for k, v in t.items() if k not in ("config",)}
        fu = rep.get("fusion") or {}
        out["fusion"] = {k: v for k, v in fu.items() if k not in ("config", "alloc_plan")}
        if "alloc_plan" in fu: out["fusion"]["alloc_plan"] = {k: v for k, v in fu["alloc_plan"].items() if not isinstance(v, (list, dict)) or len(str(v)) < 200}
        if "map_quality" in rep: out["map_quality"] = rep["map_quality"]
        for k in ("p15", "mesh_post", "fusion_mode", "fusion_path", "phases_done"):
            if k in rep: out[k] = rep[k]
        return out

    @app.get("/api/runs/<rid>")
    def api_run(rid):
        run = get_run(rid)
        rj = store.read_run_json(run)
        d = dict(rj)
        d["summary"] = store.summary(rid)
        d["mapping_report"] = report_summary(run)
        mq = run.dir / "mesh_quality.json"
        if mq.exists():
            try:
                q = json.loads(mq.read_text()); d["mesh_quality"] = q if len(mq.read_bytes()) < 60000 else {k: v for k, v in q.items() if not isinstance(v, (list, dict))}
            except Exception: d["mesh_quality"] = None
        d["imported"] = run.readonly
        d["viewable"] = (d["summary"] or {}).get("viewable")
        d["fusion_path"] = (d["mapping_report"] or {}).get("fusion_path")
        try: d["layer_manifest"] = assets.layer_manifest(run.dir, run.cache_dir)
        except Exception as e: d["layer_manifest"] = {"error": str(e)}
        return jsonify(d)

    @app.get("/api/runs/<rid>/layers")
    def api_layers(rid):
        run = get_run(rid)
        return jsonify(assets.layer_manifest(run.dir, run.cache_dir))

    def container_response(key, out, fn):
        try:
            p = astore.ensure(key, out, fn)
        except assets.Building as b:
            resp = jsonify(b.state); resp.status_code = 202; resp.headers["Retry-After"] = "1"; return resp
        except RuntimeError as e:
            return err(str(e), 500)
        return send(p, mimetype="application/octet-stream")

    @app.get("/api/runs/<rid>/layer/points")
    def api_layer_points(rid):
        run = get_run(rid)
        lod = request.args.get("lod", "0")
        if lod not in ("0", "1", "2"): return err("lod must be 0|1|2", 400)
        src = assets.points_file(run.dir)
        if src is None: return err("run has no points layer", 404)
        lod = int(lod)
        out = run.cache_dir / assets.cache_name("points", "original", lod, src)
        return container_response(f"points:{rid}:{lod}:{out.name}", out, lambda o, pr: assets.build_points(src, o, lod, pr, assets.bbox_cached(run.cache_dir, src)))

    @app.get("/api/runs/<rid>/layer/mesh")
    def api_layer_mesh(rid):
        run = get_run(rid)
        variant = request.args.get("variant", "original")
        mv = assets.mesh_variants(run.dir)
        if variant not in mv: return err(f"mesh variant {variant!r} not available (have: {', '.join(mv) or 'none'})", 404)
        lod = request.args.get("lod", "0")
        if lod == "full": lod = "2"
        if lod not in ("0", "1", "2"): return err("lod must be 0|1|2|full", 400)
        src = mv[variant]
        if request.args.get("raw") == "1":
            return send(src, name=src.name)
        lod = int(lod)
        out = run.cache_dir / assets.cache_name("mesh", variant, lod, src)
        return container_response(f"mesh:{rid}:{variant}:{lod}:{out.name}", out, lambda o, pr: assets.build_mesh(src, o, lod, pr))

    @app.get("/api/runs/<rid>/layer/trajectory")
    def api_layer_traj(rid):
        run = get_run(rid)
        c = run.dir / "trajectory.csv"
        if not c.exists(): return err("run has no trajectory", 404)
        return send(assets.trajectory_cached(run.cache_dir, c), mimetype="application/json")

    # ------------------------------------------------------------------ measurements
    def _pt(v):
        if (not isinstance(v, (list, tuple)) or len(v) != 3 or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in v)):
            raise ValueError("a point must be [x,y,z] (finite numbers)")
        return [float(x) for x in v]

    @app.get("/api/runs/<rid>/measurements")
    def api_meas(rid):
        get_run(rid); return jsonify(store.measurements(rid))

    def _default_bound(run, layer, variant=None, lod=None):
        """Real display error bound (m) of the LOD the user clicks on: client hint (variant/lod) else the default display LOD0 (the UI's first frame)."""
        try:
            b = pick.bounds_for(run.dir, run.cache_dir)
            if b["missing"]: assets.layer_manifest(run.dir, run.cache_dir)           # triggers background computation
            lod = int(lod) if lod is not None else 0
            if layer == "points": return b["points"].get(lod)
            mv = assets.mesh_variants(run.dir)
            v = variant if variant in mv else ("clean" if "clean" in mv else "original")
            return (b["mesh"].get(v) or {}).get(lod)
        except Exception:
            return None

    def _bound_meta(bound):
        """Wording of pick_error_bound_m (P1.7): the sampled-maximum LOD display error; exact picks carry no bound."""
        return {"pick_error_kind": "lod_display_sampled_max" if bound is not None else None,
                "pick_error_note": pick.BOUND_NOTE if bound is not None else None}

    def _refine_pair(run, rid, pa, pb, radius=pick.DEFAULT_RADIUS, wait_s=20.0):
        """Server-side exact refinement of two clicks on the ORIGINAL geometry -> (a, b, extra) or raises pick.PickError / pick.Building."""
        r = pick.refine(scenes, rid, run.dir, [pa, pb], radius, "auto", wait_s=wait_s)["results"]
        ra, rb = r
        pa_, pb_ = (ra["point"] if ra["snap"] != "none" else pa), (rb["point"] if rb["snap"] != "none" else pb)
        srcs = {ra["source"] if ra["snap"] != "none" else "lod_unrefined", rb["source"] if rb["snap"] != "none" else "lod_unrefined"}
        src = srcs.pop() if len(srcs) == 1 else "lod_unrefined"
        info = lambda x: {"source": x["source"] if x["snap"] != "none" else "lod_unrefined", "triangle": x["triangle"], "snap": x["snap"],
                          "dist_to_input_m": x["dist_to_input_m"], "radius_used_m": x["radius_used_m"]}
        return pa_, pb_, {"a_input": list(pa), "b_input": list(pb), "pick_source": src, "pick_error_bound_m": None, "pick_error_kind": None, "pick_error_note": None,
                          "a_pick": info(ra), "b_pick": info(rb)}

    @app.post("/api/runs/<rid>/measurements")
    def api_meas_add(rid):
        run = get_run(rid); d = body()
        try: a, b = _pt(d.get("a")), _pt(d.get("b"))
        except ValueError as e: return err(str(e), 400)
        label, layer = d.get("label", ""), d.get("layer")
        if not isinstance(label, str) or len(label) > 200: return err("label must be a string <= 200 chars", 400)
        if layer not in (None, "points", "mesh", "trajectory"): return err("layer must be points|mesh|trajectory", 400)
        refine = d.get("refine", True)
        bound = d.get("pick_error_bound_m")
        if bound is not None and (isinstance(bound, bool) or not isinstance(bound, (int, float)) or not math.isfinite(bound) or bound < 0): return err("pick_error_bound_m must be >= 0", 400)
        if bound is None:
            bound = _default_bound(run, layer, d.get("variant"), d.get("lod"))
        extra = {"a_input": a, "b_input": b, "pick_source": "lod_unrefined", "pick_error_bound_m": bound, "a_pick": None, "b_pick": None}
        extra.update(_bound_meta(bound))
        warn = None
        if refine and layer != "trajectory":
            try:
                a, b, extra = _refine_pair(run, rid, a, b, float(d.get("radius_m", pick.DEFAULT_RADIUS)))
                if extra["pick_source"] == "lod_unrefined": extra["pick_error_bound_m"] = bound; extra.update(_bound_meta(bound))
            except pick.Building as e: warn = "refine: scene still building (" + e.state.get("msg", "") + ")"
            except pick.PickError as e: warn = f"refine: {e}"
        m = store.add_measurement(rid, a, b, label, layer, extra)
        if warn: m["refine_error"] = warn; store.patch_measurement(rid, m["id"], {"refine_error": warn})
        return jsonify(m), 201

    @app.delete("/api/runs/<rid>/measurements/<mid>")
    def api_meas_del(rid, mid):
        get_run(rid)
        return jsonify({"ok": True}) if valid_id(mid) and store.delete_measurement(rid, mid) else err("unknown measurement", 404)

    @app.patch("/api/runs/<rid>/measurements/<mid>")
    def api_meas_patch(rid, mid):
        run = get_run(rid); d = body(); patch = {}
        if d.get("refine"):
            cur = next((m for m in store.measurements(rid) if m["id"] == mid), None)
            if cur is None: return err("unknown measurement", 404)
            try:
                a, b, extra = _refine_pair(run, rid, cur.get("a_input") or cur["a"], cur.get("b_input") or cur["b"], float(d.get("radius_m", pick.DEFAULT_RADIUS)))
                patch.update(extra); patch.update(a=a, b=b, refine_error=None)
            except pick.Building as e: return jsonify(e.state), 202
            except pick.PickError as e: return err(str(e), e.status)
        if "label" in d:
            if not isinstance(d["label"], str) or len(d["label"]) > 200: return err("label must be a string <= 200 chars", 400)
            patch["label"] = d["label"]
        if "reference_m" in d:
            v = d["reference_m"]
            if v is not None and (isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v <= 0): return err("reference_m must be > 0 or null", 400)
            patch["reference_m"] = None if v is None else float(v)
        if "reference_source" in d:
            if d["reference_source"] is not None and (not isinstance(d["reference_source"], str) or len(d["reference_source"]) > 200): return err("reference_source must be a string <= 200 chars", 400)
            patch["reference_source"] = d["reference_source"]
        m = store.patch_measurement(rid, mid, patch) if valid_id(mid) else None
        return jsonify(m) if m else err("unknown measurement", 404)

    # ------------------------------------------------------------------ exact picking (original geometry)
    def pick_call(fn, rid, *a, **kw):
        run = get_run(rid)
        try:
            return jsonify(fn(scenes, rid, run.dir, *a, **kw))
        except pick.Building as b:
            resp = jsonify(b.state); resp.status_code = 202; resp.headers["Retry-After"] = "1"; return resp
        except pick.PickError as e:
            return err(str(e), e.status)

    @app.post("/api/runs/<rid>/pick/refine")
    def api_pick_refine(rid):
        d = body()
        return pick_call(pick.refine, rid, d.get("points"), d.get("radius_m", pick.DEFAULT_RADIUS), d.get("source", "auto"))

    @app.post("/api/runs/<rid>/pick/ray")
    def api_pick_ray(rid):
        d = body()
        return pick_call(pick.ray, rid, d.get("origin"), d.get("dir"), d.get("source", "mesh"))

    @app.get("/api/runs/<rid>/pick/status")
    def api_pick_status(rid):
        get_run(rid); return jsonify({"scenes": [x for x in scenes.stats() if x["run"] == rid]})

    # ------------------------------------------------------------------ absolute accuracy (thin wrapper, agent C's module)
    @app.get("/api/runs/<rid>/accuracy")
    def api_accuracy(rid):
        """Always {level, statement, grade_text, evidence, n_items, items[], warnings[]} (+ all absacc.evaluate_run fields); see appinfo.normalize_accuracy."""
        run = get_run(rid)
        try:
            from . import absacc
            fn = absacc.evaluate_run
        except (ImportError, AttributeError):
            return jsonify(appinfo.normalize_accuracy(None, "p15.absacc.evaluate_run is not available in this build", rid))
        try:
            return jsonify(appinfo.normalize_accuracy(fn(run.dir), None, rid))
        except Exception as e:
            bus.warn("server", f"accuracy evaluation of {rid} failed: {type(e).__name__}: {e}", run=rid)
            return jsonify(appinfo.normalize_accuracy(None, f"{type(e).__name__}: {e}", rid))

    # ------------------------------------------------------------------ app info / UI alignment (P1.7)
    @app.get("/api/app")
    def api_app(): return jsonify(appinfo.app_info(cfg))

    @app.get("/api/ui/tokens")
    def api_ui_tokens():
        try:
            return jsonify(appinfo.ui_tokens())
        except OSError as e:
            return err(f"theme.css not readable: {e}", 404)

    # ------------------------------------------------------------------ export / files / delete
    @app.get("/api/runs/<rid>/export")
    def api_export(rid):
        run = get_run(rid)
        layer = request.args.get("layer", "points"); variant = request.args.get("variant", "original")
        fmt = request.args.get("format"); frame = request.args.get("frame")
        if not re.fullmatch(r"[a-z0-9]{1,12}", variant or "") or (fmt and not re.fullmatch(r"[a-z0-9]{1,8}", fmt)):
            return err("bad variant/format", 400)
        try:
            if layer == "measurements":
                data, name, mt = exports.measurements_export(run, store.measurements(rid), fmt or "csv")
                resp = Response(data, mimetype=mt); resp.headers["Content-Disposition"] = f'attachment; filename="{name}"'; return resp
            ex = exports.bundle(run, store.measurements(rid)) if layer == "bundle" else exports.resolve(run, layer, variant, fmt, frame, store=astore)
        except exports.ExportError as e:
            return err(str(e), e.status)
        return send(ex.path, ex.name, ex.mimetype, attach=True)

    @app.get("/api/runs/<rid>/files/<path:name>")
    def api_file(rid, name):
        run = get_run(rid)
        p = run.file(name)
        if p is None: return err("file not available", 404)
        mt = {"json": "application/json", "html": "text/html", "png": "image/png", "log": "text/plain"}.get(name.rsplit(".", 1)[-1], "application/octet-stream")
        return send(p, name=Path(name).name, mimetype=mt)

    @app.delete("/api/runs/<rid>")
    def api_run_delete(rid):
        run = get_run(rid)
        if app.jm and app.jm.run_active(rid): return err("run has an active job; cancel it first", 409)
        try: store.delete(rid)
        except PermissionError as e: return err(str(e), 403)
        scenes.clear(rid)
        bus.close_run(rid); bus.publish_event("run", {"run_id": rid, "deleted": True})
        bus.info("server", f"run {rid} deleted")
        return jsonify({"ok": True})

    return app


def parse_extra(items):
    out = {}
    for it in items or []:
        if "=" not in it: raise SystemExit(f"--extra-results expects name=path, got {it!r}")
        k, v = it.split("=", 1)
        p = Path(v).expanduser()
        if not p.is_absolute(): p = (Path.cwd() / p)
        out[k] = p
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="127.0.0.1"); ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--sessions-root", default="~/motion_datasets/mapping/sessions")
    ap.add_argument("--data-dir", default=str(MAPPING_ROOT / "work" / "console"))
    ap.add_argument("--gpu-lock", choices=["job", "stage", "none"], default="job", help="job: wrap the whole pipeline in `flock /tmp/p15_gpu.lock`; stage: lock only the fusion stage; none")
    ap.add_argument("--extra-results", action="append", default=[], metavar="NAME=PATH", help="register an existing result dir as a read-only run (repeatable)")
    a = ap.parse_args(argv)
    if a.port == 3080: raise SystemExit("port 3080 belongs to another tool")
    cfg = Config(a.data_dir, a.sessions_root, parse_extra(a.extra_results), a.host, a.port, gpu_lock=a.gpu_lock)
    import signal
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(SystemExit(0)))
    app = create_app(cfg)
    print(f"P1.5 console: http://{a.host}:{a.port}/   data-dir {cfg.data_dir}", flush=True)
    app.run(host=a.host, port=a.port, threaded=True, debug=False, use_reloader=False)


if __name__ == "__main__":
    main()
