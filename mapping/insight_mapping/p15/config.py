"""Console settings: defaults < config/mapping_console.yaml < user file < MAPPING_* env < command line.

    python -m insight_mapping.p15.config [--show|--json|--shell] [--port N] [--data-dir D] ...

Used by start.sh / stop.sh / status.sh / scripts/*.sh (``--shell`` prints ``export MAPPING_CFG_<KEY>=...`` lines) and importable:

    from insight_mapping.p15.config import load
    s = load()          # -> Settings (attribute access + .as_dict() + .sources)

User override file: ``$MAPPING_CONFIG`` (must exist) else ``~/.config/insight-mapping/console.yaml`` (optional).
Keys and meaning: docs/P17_OPERATIONS.md, example: config/mapping_console.example.yaml.
YAML is parsed with PyYAML when importable, else with a minimal fallback parser (flat ``key: value`` + one-level mappings).
No third-party dependency is required.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import shlex
import sys
from pathlib import Path

MAPPING_ROOT = Path(__file__).resolve().parents[2]
BASE_FILE = MAPPING_ROOT / "config" / "mapping_console.yaml"
USER_FILE = Path("~/.config/insight-mapping/console.yaml").expanduser()
RESERVED_PORTS = {3080: "port 3080 belongs to another tool"}
GPU_LOCKS = ("job", "stage", "none")
LOG_LEVELS = ("debug", "info", "warn", "error")

DEFAULTS = {
    "sessions_root": "~/motion_datasets/mapping/sessions",
    "data_dir": str(MAPPING_ROOT / "work" / "console"),
    "host": "127.0.0.1",
    "port": 8765,
    "gpu_lock": "job",
    "gpu_budget_mib": 0,            # 0 = automatic (free GPU memory minus reserve); applied through MAPPING_GPU_BUDGET_MIB if the server supports it
    "log_level": "info",
    "keep_runs": 20,                # clean helper hint: keep the newest N runs per dataset
    "cache_max_age_days": 60,       # clean helper hint: caches of datasets unused for this long are candidates
    "start_timeout_s": 40,          # start.sh: wait this long for the API
    "stop_timeout_s": 20,           # stop.sh: graceful wait before SIGKILL
    "extra_results": {},            # name -> path of read-only result dirs registered as runs
}
ENV_KEYS = {k: "MAPPING_" + k.upper() for k in DEFAULTS if k != "extra_results"}


class ConfigError(ValueError):
    pass


# ---------------------------------------------------------------- YAML
def _scalar(s: str):
    s = s.strip()
    if s in ("", "~", "null", "Null", "NULL"): return None
    if s.lower() in ("true", "yes", "on"): return True
    if s.lower() in ("false", "no", "off"): return False
    if len(s) >= 2 and s[0] == s[-1] and s[0] in "'\"": return s[1:-1]
    if re.fullmatch(r"[-+]?\d+", s): return int(s)
    if re.fullmatch(r"[-+]?\d*\.\d+([eE][-+]?\d+)?", s): return float(s)
    return s


def _strip_comment(line: str) -> str:
    out, q = [], None
    for i, ch in enumerate(line):
        if q:
            if ch == q: q = None
        elif ch in "'\"": q = ch
        elif ch == "#" and (i == 0 or line[i - 1] in " \t"): break
        out.append(ch)
    return "".join(out).rstrip()


def mini_yaml(text: str) -> dict:
    """Fallback parser: top-level ``key: value`` and one nested level of ``  name: value``."""
    res: dict = {}
    cur = None
    for n, raw in enumerate(text.splitlines(), 1):
        line = _strip_comment(raw)
        if not line.strip(): continue
        indent = len(line) - len(line.lstrip(" "))
        if "\t" in line[:indent + 1]: raise ConfigError(f"line {n}: tabs are not allowed")
        if ":" not in line: raise ConfigError(f"line {n}: expected 'key: value'")
        k, v = line.strip().split(":", 1)
        k = k.strip()
        if indent == 0:
            if v.strip() == "":
                res[k] = {}; cur = k
            else:
                res[k] = _scalar(v); cur = None
        else:
            if cur is None: raise ConfigError(f"line {n}: unexpected indentation")
            res[cur][k] = _scalar(v)
    return res


def read_yaml(path: Path) -> dict:
    text = Path(path).read_text(encoding="utf-8")
    try:
        import yaml
    except ImportError:
        return mini_yaml(text)
    try:
        d = yaml.safe_load(text)
    except Exception as e:
        raise ConfigError(f"{path}: invalid YAML: {e}")
    if d is None: return {}
    if not isinstance(d, dict): raise ConfigError(f"{path}: top level must be a mapping")
    return d


# ---------------------------------------------------------------- settings
class Settings:
    def __init__(self, values: dict, sources: dict, files: list):
        self._v, self.sources, self.files = values, sources, files

    def __getattr__(self, k):
        try: return self.__dict__["_v"][k]
        except KeyError: raise AttributeError(k)

    def as_dict(self) -> dict: return dict(self._v)

    @property
    def url(self) -> str:
        return f"http://{self.host}:{self.port}/"

    @property
    def state_dir(self) -> Path:
        return Path(self.data_dir) / "run"

    @property
    def pid_file(self) -> Path: return self.state_dir / "console.pid"

    @property
    def meta_file(self) -> Path: return self.state_dir / "console.json"

    @property
    def out_file(self) -> Path: return self.state_dir / "server.out"

    @property
    def server_log(self) -> Path: return Path(self.data_dir) / "server.log"


def _coerce(k: str, v, where: str):
    try:
        if k in ("port", "gpu_budget_mib", "keep_runs", "cache_max_age_days", "start_timeout_s", "stop_timeout_s"):
            if isinstance(v, bool): raise ValueError
            v = int(v)
            if v < 0 or (k == "port" and not 1 <= v <= 65535): raise ValueError
        elif k in ("sessions_root", "data_dir", "host"):
            if v is None or str(v).strip() == "": raise ValueError
            v = str(v)
        elif k == "gpu_lock":
            v = str(v).lower()
            if v not in GPU_LOCKS: raise ValueError
        elif k == "log_level":
            v = str(v).lower()
            if v not in LOG_LEVELS: raise ValueError
        elif k == "extra_results":
            if v is None: v = {}
            if not isinstance(v, dict): raise ValueError
            v = {str(a): str(b) for a, b in v.items()}
    except (ValueError, TypeError):
        hint = {"gpu_lock": "one of " + "/".join(GPU_LOCKS), "log_level": "one of " + "/".join(LOG_LEVELS), "port": "integer 1..65535",
                "extra_results": "mapping name: path"}.get(k, "a valid value")
        raise ConfigError(f"{where}: bad value for '{k}': {v!r} (expected {hint})")
    return v


def load(overrides: dict | None = None, env: dict | None = None, base_file: Path | None = None) -> Settings:
    env = os.environ if env is None else env
    vals = dict(DEFAULTS); src = {k: "default" for k in vals}
    files = []

    def merge(d: dict, label: str):
        for k, v in d.items():
            if k not in DEFAULTS:
                raise ConfigError(f"{label}: unknown key '{k}' (known: {', '.join(DEFAULTS)})")
            vals[k] = _coerce(k, v, label); src[k] = label

    bf = Path(base_file) if base_file else BASE_FILE
    if bf.is_file():
        merge(read_yaml(bf), str(bf)); files.append(str(bf))
    uf = env.get("MAPPING_CONFIG")
    if uf:
        p = Path(uf).expanduser()
        if not p.is_file(): raise ConfigError(f"MAPPING_CONFIG={uf}: file not found")
        merge(read_yaml(p), str(p)); files.append(str(p))
    elif USER_FILE.is_file():
        merge(read_yaml(USER_FILE), str(USER_FILE)); files.append(str(USER_FILE))
    for k, ev in ENV_KEYS.items():
        if env.get(ev) not in (None, ""):
            vals[k] = _coerce(k, env[ev], ev); src[k] = "env " + ev
    for k, v in (overrides or {}).items():
        if v is not None:
            vals[k] = _coerce(k, v, "command line"); src[k] = "command line"
    # normalise paths: relative paths in files/env are relative to mapping/, on the command line to the current directory
    for k in ("sessions_root", "data_dir"):
        p = Path(str(vals[k])).expanduser()
        base = Path.cwd() if src[k] == "command line" else MAPPING_ROOT
        vals[k] = str(p if p.is_absolute() else (base / p).resolve())
    vals["extra_results"] = {n: str(Path(p).expanduser() if Path(p).expanduser().is_absolute() else (MAPPING_ROOT / Path(p).expanduser()))
                             for n, p in vals["extra_results"].items()}
    if vals["port"] in RESERVED_PORTS:
        raise ConfigError(f"port {vals['port']}: {RESERVED_PORTS[vals['port']]}")
    if vals["host"] not in ("127.0.0.1", "localhost", "::1"):
        src["host"] += "  (WARNING: non-loopback host exposes the console to the network; there is no authentication)"
    return Settings(vals, src, files)


def server_args(s: Settings) -> list[str]:
    """Command-line arguments for ``python -m insight_mapping.p15.server``."""
    a = ["--host", s.host, "--port", str(s.port), "--sessions-root", s.sessions_root, "--data-dir", s.data_dir, "--gpu-lock", s.gpu_lock]
    for n, p in s.extra_results.items():
        a += ["--extra-results", f"{n}={p}"]
    return a


def server_env(s: Settings) -> dict:
    """Extra environment for the server process (settings the server may read without new CLI flags)."""
    return {"MAPPING_GPU_BUDGET_MIB": str(s.gpu_budget_mib), "MAPPING_LOG_LEVEL": s.log_level}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host"); ap.add_argument("--port", type=int); ap.add_argument("--data-dir"); ap.add_argument("--sessions-root")
    ap.add_argument("--gpu-lock", choices=GPU_LOCKS)
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--show", action="store_true", help="human readable table with the source of every value (default)")
    g.add_argument("--json", action="store_true"); g.add_argument("--shell", action="store_true", help="export MAPPING_CFG_* lines for bash")
    a = ap.parse_args(argv)
    ov = {"host": a.host, "port": a.port, "data_dir": a.data_dir, "sessions_root": a.sessions_root, "gpu_lock": a.gpu_lock}
    try:
        s = load(ov)
    except ConfigError as e:
        print(f"config error: {e}", file=sys.stderr)
        return 2
    d = s.as_dict()
    if a.json:
        print(json.dumps({"values": d, "sources": s.sources, "files": s.files, "url": s.url}, ensure_ascii=False, indent=1))
    elif a.shell:
        for k, v in d.items():
            if k == "extra_results": continue
            print(f"export MAPPING_CFG_{k.upper()}={shlex.quote(str(v))}")
        print(f"export MAPPING_CFG_STATE_DIR={shlex.quote(str(s.state_dir))}")
        print(f"export MAPPING_CFG_URL={shlex.quote(s.url)}")
    else:
        w = max(len(k) for k in d)
        for k, v in d.items():
            print(f"  {k:<{w}} = {v}    [{s.sources[k].replace(str(MAPPING_ROOT) + '/', 'mapping/')}]")
        print("  files: " + (", ".join(s.files) or "(none)"))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
