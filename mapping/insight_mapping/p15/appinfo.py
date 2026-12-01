"""P1.7 — app-info / capture-UI alignment interface and the stable shape of the accuracy endpoint.

``GET /api/app``        -> {name, version, baseline, api_version, capabilities[], paths{data_dir, sessions_root}, ui{tokens_url, contract_version, embed}, gpu_peak_definition}
``GET /api/ui/tokens``  -> design tokens parsed from ``web/theme.css`` (``:root`` custom properties) as JSON
``normalize_accuracy``  -> {level, statement, grade_text, evidence, n_items, items[], warnings[]} (+ every original ``absacc.evaluate_run`` field)

``mapping/VERSION`` holds the product version (1.0.x; baseline tag v1.0.0).  Documented in docs/P15_CONSOLE.md ("与采集端 UI 对齐").
"""
from __future__ import annotations

import hashlib
import re
from pathlib import Path

MAPPING_ROOT = Path(__file__).resolve().parents[2]
WEB_DIR = Path(__file__).resolve().parent / "web"
API_VERSION = "1.7"
UI_CONTRACT_VERSION = "1.0"        # bump when a token is renamed/removed (adding tokens keeps the number)
NAME = "insight-mapping-console"
BASELINE = "v1.0.0"

CAPABILITIES = [
    "datasets", "jobs", "job_phases:core+post", "reconstruction_modes:fast|standard|fine", "fusion_path", "fusion_attempts",
    "gpu_peak_unified", "pick_refine", "pick_ray", "measurements", "accuracy_report", "exports:ply|pcd|glb|obj|csv", "lod_display_error",
    "ui_tokens", "embed_mode",
]

_VAR = re.compile(r"(--[A-Za-z0-9_-]+)\s*:\s*([^;]+);")
_GROUPS = [("surface", ("--bg", "--surface", "--panel-bg", "--border")), ("text", ("--text",)), ("accent", ("--accent",)),
           ("state", ("--c-ok", "--c-warn", "--c-err", "--c-info", "--ok-bg", "--warn-bg", "--err-bg", "--info-bg", "--mute-bg")),
           ("domain", ("--c-select", "--c-measure", "--c-approx")), ("spacing", ("--sp-",)), ("radius", ("--r-",)),
           ("type", ("--font-", "--fs-")), ("elevation", ("--shadow-", "--blur")), ("motion", ("--t-",))]


def read_version() -> str:
    try:
        v = (MAPPING_ROOT / "VERSION").read_text().strip().splitlines()[0].strip()
        return v or "0.0.0"
    except Exception:
        return "0.0.0"


def app_info(cfg) -> dict:
    return {"name": NAME, "version": read_version(), "baseline": BASELINE, "api_version": API_VERSION, "capabilities": list(CAPABILITIES),
            "paths": {"data_dir": str(cfg.data_dir), "sessions_root": str(Path(cfg.sessions_root).expanduser())},
            "ui": {"tokens_url": "/api/ui/tokens", "contract_version": UI_CONTRACT_VERSION,
                   "embed": {"query": "embed=1", "effect": "hides the top bar (and the page chrome) so the capture UI can iframe the console", "example": "/?embed=1"}},
            "gpu_peak_definition": "max over time of nvidia-smi per-pid used_memory summed over the job process tree (includes CUDA context + allocator pool)"}


def _group_of(name: str) -> str:
    for g, prefixes in _GROUPS:
        for p in prefixes:
            if name == p or name.startswith(p):
                return g
    return "other"


def ui_tokens(theme: Path | None = None) -> dict:
    """Parse the ``:root { ... }`` custom properties of web/theme.css (comments stripped)."""
    f = Path(theme) if theme else WEB_DIR / "theme.css"
    txt = f.read_text(encoding="utf-8")
    nc = re.sub(r"/\*.*?\*/", "", txt, flags=re.S)
    m = re.search(r":root\s*\{(.*?)\}", nc, flags=re.S)
    body = m.group(1) if m else ""
    tokens = {k: v.strip() for k, v in _VAR.findall(body)}
    scheme = re.search(r"color-scheme\s*:\s*([^;]+);", body)
    groups: dict = {}
    for k, v in tokens.items():
        groups.setdefault(_group_of(k), {})[k] = v
    return {"contract_version": UI_CONTRACT_VERSION, "source": "web/theme.css", "sha256": hashlib.sha256(txt.encode()).hexdigest()[:16],
            "color_scheme": scheme.group(1).strip() if scheme else None, "count": len(tokens), "tokens": tokens, "groups": groups,
            "css": ":root{" + ";".join(f"{k}:{v}" for k, v in tokens.items()) + "}"}


# ------------------------------------------------------------------------------------------------ accuracy endpoint shape
_LEVEL_STATEMENT = {
    "NOT_EVALUATED": "NOT EVALUATED – no independent reference (need grade A/B item with stated 1σ uncertainty)",
    "INDICATIVE": "INDICATIVE ONLY – item-level comparison against independent references, no map-wide accuracy claim",
    "EVALUATED": "EVALUATED – see evidence",
}
_GRADE_TEXT = {"NOT_EVALUATED": "NOT EVALUATED", "INDICATIVE": "INDICATIVE", "EVALUATED": "EVALUATED"}


def normalize_accuracy(res: dict | None, error: str | None = None, run_id: str | None = None) -> dict:
    """Stable ``/api/runs/<run>/accuracy`` payload.  Always present: level, statement, grade_text, evidence, n_items, items[], warnings[].
    All original ``absacc.evaluate_run`` fields are kept (backward compatible: level, grade, statement, n_reference_items, ... read by the web UI)."""
    r = dict(res or {})
    warnings = list(r.get("warnings") or [])
    level = str(r.get("level") or ("EVALUATED" if r.get("evaluated") else "NOT_EVALUATED")).upper().replace(" ", "_")
    if level not in _LEVEL_STATEMENT:
        warnings.append(f"unknown accuracy level {level!r} reported by the evaluator; shown as NOT_EVALUATED")
        level = "NOT_EVALUATED"
    if error:
        warnings.append(f"accuracy evaluation failed: {error}")
        level = "NOT_EVALUATED"
    items = r.get("items")
    items = list(items) if isinstance(items, (list, tuple)) else []
    statement = r.get("statement") or r.get("grade_statement") or _LEVEL_STATEMENT[level]
    if level == "NOT_EVALUATED" and not str(statement).upper().startswith("NOT EVALUATED"):
        statement = _LEVEL_STATEMENT["NOT_EVALUATED"]
    grade_text = r.get("grade_statement") or _GRADE_TEXT[level]
    if r.get("downgrade_note"): warnings.append(str(r["downgrade_note"]))
    if r.get("n_flagged_lod"): warnings.append(f"{r['n_flagged_lod']} item(s) rest on LOD-based picks (down-weighted, error bound added)")
    for x in (r.get("missing") or []):
        warnings.append(f"missing: {x}")
    ex = r.get("excluded") or []
    if ex: warnings.append(f"{len(ex)} item(s) excluded: " + "; ".join(f"{e.get('id')}: {e.get('reason')}" for e in ex[:5]) + (" ..." if len(ex) > 5 else ""))
    evidence = {"reference_file": r.get("reference_file"), "n_reference_items": r.get("n_reference_items", 0), "n_measurements": r.get("n_measurements", 0),
                "n_used": r.get("n_used", 0), "n_flagged_lod": r.get("n_flagged_lod", 0), "target_pct": r.get("target_pct"),
                "grade": r.get("grade", "none"), "aggregate": r.get("aggregate"), "policy": r.get("policy"),
                "self_consistency_note": r.get("self_consistency_note")}
    out = {**r, "run": r.get("run") or run_id, "level": level, "statement": statement, "grade_text": grade_text, "evidence": evidence,
           "n_items": len(items), "items": items, "warnings": warnings, "grade": r.get("grade", "none"), "evaluated": level in ("INDICATIVE", "EVALUATED"),
           "n_reference_items": r.get("n_reference_items", 0)}
    if error: out["error"] = error
    return out
