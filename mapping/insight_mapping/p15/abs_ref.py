"""P1.5 D — reference-file schema, evidence grades and validation for absolute-accuracy evaluation.

CORE RULE: self-consistency numbers (loop closure, plane thickness, split-half, revisit, VIO-vs-vision scale ratio,
native-vs-SGBM disparity, ...) are NEVER absolute accuracy.  Absolute accuracy needs an *independent* reference of grade
A or B *with a stated 1-sigma uncertainty*.

Evidence grades
    A  independent, traceable reference (laser distance meter, calibrated tape/steel rule, surveyed targets, known-size
       fiducial board with measured print size, total station, external mocap) with stated uncertainty.
    B  known-dimension object / architectural dimension measured by the user with a tape, stated uncertainty.
    C  cross-sensor / cross-method consistency (SGBM vs native depth, VIO vs visual, theory curves).  "consistency only".
    D  user estimate / recollection / nominal catalogue value ("about 3 m", "standard door").  REJECTED as a reference.

A reference item that claims A but is too coarse (relative u above ``A_MAX_REL``/abs) is auto-downgraded to B, a B that is too
coarse (> ``B_MAX_REL``) is downgraded to C (= not usable as absolute reference).  Wording of the instrument/notes that
betrays an estimate ("about", "~", "estimate", "大概", "约", "记得"...) forces grade D.
"""
from __future__ import annotations

import json
import math
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Optional

import numpy as np

GRADES = ("A", "B", "C", "D")
ABSOLUTE_GRADES = ("A", "B")          # only these can ever support an "absolute accuracy" statement
A_MAX_REL, A_MAX_ABS_M = 0.003, 0.002  # grade A: u <= 0.3 % of value or 2 mm
B_MAX_REL = 0.010                      # grade B: u <= 1 % of value (a 3 m tape baseline: 3 cm)
ITEM_TYPES = ("distance_points", "scale_bar", "plane_distance", "fiducial_board", "trajectory_length",
              "closed_loop_known_return", "known_object")
LENGTH_TYPES = ("distance_points", "scale_bar", "known_object", "trajectory_length")
ESTIMATE_WORDS = re.compile(
    r"(\b(estimate[ds]?|guess(ed)?|recall|remember(ed)?|nominal|by eye|eyeballed?|paced?|standard (door|width|size|dimension|height))\b|"
    r"估计|估算|记得|印象|目测|步测|标称|标准(门|宽|尺寸|高度)|"
    r"(\b(about|approx\.?|approximately|around|roughly)\s*[0-9]|~\s*[0-9]|[约大概]+\s*[0-9]|[0-9.]+\s*(m|米|cm|mm)?\s*左右))", re.I)
# instruments that may justify grade A (traceable).  Anything else claiming A is downgraded to B with a warning.
TRACEABLE_WORDS = re.compile(r"(laser|激光|测距|total.?station|全站|steel.?(tape|rule)|钢卷尺|钢尺|calibrated|校准|mocap|motion.?capture|"
                             r"动捕|survey|gauge.?block|量块|interferom|printed.?board.*measured|fiducial)", re.I)


@dataclass
class RefItem:
    id: str
    type: str
    value: Optional[float]            # measured value, metres (or 0 for closed_loop_known_return); None for fiducial_board
    u: Optional[float]                # 1-sigma uncertainty, metres
    grade: str                        # claimed grade
    instrument: str = ""
    by: str = ""
    when: str = ""
    notes: str = ""
    params: dict = field(default_factory=dict)   # type specific, see config/p15_reference_template.yaml
    # --- result of validation
    eff_grade: str = "D"              # effective grade after rules
    usable: bool = False
    problems: list = field(default_factory=list)   # reasons for rejection / downgrade

    def to_dict(self):
        return {k: v for k, v in self.__dict__.items()}


# ---------------------------------------------------------------------------------------------------------- parsing
_UNC_RE = re.compile(r"(?:±|\+/-|\+-|u\s*=|sigma\s*=)\s*([0-9.]+)\s*(mm|cm|m|%)?", re.I)
_GRADE_RE = re.compile(r"grade\s*[=:]\s*([ABCD])", re.I)


def parse_reference_source(src: Any) -> dict:
    """Parse the console's free-form ``reference_source`` into {instrument, u_m|u_rel, grade}.
    Accepted: dict {instrument,u_mm|u_m|u_rel,grade}; string like "laser Bosch GLM50; ±1.5 mm; grade=A" / "tape; u=3 mm".
    Anything unparsable (None, "estimate", "user") -> empty dict -> validation then rejects (missing uncertainty / grade)."""
    if src is None:
        return {}
    if isinstance(src, dict):
        d = dict(src)
        if "u_mm" in d and "u" not in d:
            d["u"] = float(d["u_mm"]) / 1e3
        if "u_m" in d and "u" not in d:
            d["u"] = float(d["u_m"])
        return d
    s = str(src)
    d: dict = {"instrument": s.split(";")[0].strip()}
    m = _UNC_RE.search(s)
    if m:
        v, unit = float(m.group(1)), (m.group(2) or "mm").lower()
        if unit == "%":
            d["u_rel"] = v / 100.0
        else:
            d["u"] = v * {"mm": 1e-3, "cm": 1e-2, "m": 1.0}[unit]
    g = _GRADE_RE.search(s)
    if g:
        d["grade"] = g.group(1).upper()
    d["notes"] = s
    return d


def _num(x):
    try:
        v = float(x)
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def validate_item(it: RefItem) -> RefItem:
    """Fill ``eff_grade`` / ``usable`` / ``problems``.  Never raises."""
    P = it.problems
    P.clear()
    g = str(it.grade or "").strip().upper()
    if it.type not in ITEM_TYPES:
        P.append(f"unknown type '{it.type}' (allowed: {', '.join(ITEM_TYPES)})")
    if g not in GRADES:
        P.append(f"grade '{it.grade}' is not one of A/B/C/D")
        g = "D"
    txt = f"{it.instrument} {it.notes}"
    if g in ABSOLUTE_GRADES and ESTIMATE_WORDS.search(txt):
        P.append("instrument/notes read like an estimate (approx./about/约/估计/standard...) -> forced to grade D")
        g = "D"
    if not str(it.instrument or "").strip() and g in ABSOLUTE_GRADES:
        P.append("no instrument stated -> cannot be grade A/B")
        g = "D"
    # P1.6 (stricter, nothing weakened): the operator states the scene was changed after the capture -> not a valid reference
    sc = it.params.get("scene_unchanged")
    if sc is not None and str(sc).strip().lower() in ("false", "no", "n", "0", "否", "已变", "changed"):
        P.append("operator states the scene changed after the capture -> forced to grade D")
        g = "D"
    # value
    needs_value = it.type != "fiducial_board"
    v = _num(it.value)
    if needs_value and v is None:
        P.append("missing/invalid measured value")
    if needs_value and v is not None and v < 0:
        P.append("negative measured value")
    # uncertainty
    u = _num(it.u)
    if it.type == "fiducial_board":
        # uncertainty of the printed size sits in params.size_u_m
        u = _num(it.params.get("size_u_m"))
        v = _num(it.params.get("size_m"))
        if v is None or v <= 0:
            P.append("fiducial_board needs params.size_m > 0 (printed edge length of the marker / checker square)")
        if u is None:
            P.append("fiducial_board needs params.size_u_m (1-sigma of the MEASURED print size)")
    if u is None or u <= 0:
        P.append("missing or non-positive 1-sigma uncertainty -> rejected (a reference without uncertainty is not a reference)")
        u = None
    if g == "D":
        P.append("grade D (estimate / recollection) is rejected as a reference")
    if g == "C":
        P.append("grade C = cross-sensor consistency, not an absolute reference")
    # coarse-ness downgrade
    if u is not None and v not in (None, 0.0) and g in ABSOLUTE_GRADES:
        rel = u / v
        if g == "A" and not (rel <= A_MAX_REL or u <= A_MAX_ABS_M):
            P.append(f"u/value = {rel * 100:.2f} % too coarse for grade A -> downgraded to B")
            g = "B"
        if g == "A" and not TRACEABLE_WORDS.search(txt):
            P.append("instrument is not recognisable as traceable (laser meter/steel tape/total station/mocap/fiducial) -> downgraded to B")
            g = "B"
        if g == "B" and rel > B_MAX_REL:
            P.append(f"u/value = {rel * 100:.2f} % > {B_MAX_REL * 100:.0f} % too coarse for grade B -> downgraded to C (unusable as absolute)")
            g = "C"
    elif u is not None and v == 0.0 and it.type == "closed_loop_known_return" and g == "A" and u > A_MAX_ABS_M:
        P.append("closed-loop return uncertainty > 2 mm -> downgraded to B")
        g = "B"
    it.eff_grade = g
    it.usable = (g in ABSOLUTE_GRADES) and u is not None and (v is not None or not needs_value) and \
        not any(p.startswith(("unknown type", "missing/invalid", "negative", "fiducial_board needs")) for p in P)
    return it


def _item_from_dict(d: dict, i: int) -> RefItem:
    d = dict(d)
    src = parse_reference_source(d.pop("reference_source", None)) if "reference_source" in d else {}
    u = d.get("u", d.get("u_m"))
    if u is None and "u_mm" in d:
        u = _num(d["u_mm"]) and float(d["u_mm"]) / 1e3
    if u is None:
        u = src.get("u")
    val = d.get("value", d.get("value_m", d.get("reference_m")))
    if u is None and src.get("u_rel") is not None and _num(val):
        u = src["u_rel"] * float(val)
    params = dict(d.get("params") or {})
    for k in ("a", "b", "a_map", "b_map", "measurement_id", "stamp_ns", "t0_ns", "t1_ns", "frame_index", "dictionary", "marker_id",
              "size_m", "size_u_m", "pattern", "square_m", "sensor_offset_m", "sensor_offset_u_m", "aim_deg_u", "roi", "polygon_world",
              "scene_unchanged", "console_label", "sigma_d_m", "endpoint_source", "link_mode", "retro"):
        if k in d and k not in params:
            params[k] = d[k]
    return RefItem(id=str(d.get("id", f"item{i}")), type=str(d.get("type", "distance_points")), value=_num(val), u=_num(u),
                   grade=str(d.get("grade", src.get("grade", "D"))), instrument=str(d.get("instrument", src.get("instrument", "")) or ""),
                   by=str(d.get("by", d.get("who", "")) or ""), when=str(d.get("when", "") or ""),
                   notes=str(d.get("notes", src.get("notes", "")) or ""), params=params)


@dataclass
class ReferenceSet:
    dataset_id: str
    items: list
    meta: dict = field(default_factory=dict)
    file_problems: list = field(default_factory=list)

    @property
    def usable(self):
        return [i for i in self.items if i.usable]

    @property
    def rejected(self):
        return [i for i in self.items if not i.usable]

    def by_type(self, *types):
        return [i for i in self.usable if i.type in types]

    def best_grade(self) -> str:
        g = [i.eff_grade for i in self.usable]
        return "A" if "A" in g else ("B" if "B" in g else "none")

    def summary(self) -> dict:
        cnt = {k: 0 for k in GRADES}
        for i in self.items:
            cnt[i.eff_grade] += 1
        return {"dataset_id": self.dataset_id, "n_items": len(self.items), "n_usable": len(self.usable),
                "grade_counts_effective": cnt, "best_usable_grade": self.best_grade(),
                "rejected": [{"id": i.id, "type": i.type, "claimed": i.grade, "effective": i.eff_grade, "reasons": i.problems} for i in self.rejected],
                "downgraded_or_warned": [{"id": i.id, "claimed": i.grade, "effective": i.eff_grade, "notes": i.problems} for i in self.usable if i.problems],
                "file_problems": self.file_problems}


def load_reference(path_or_obj, *, session_dir=None, run_dir=None, verify_checksum: bool = True) -> ReferenceSet:
    """Load YAML/JSON reference file (or an already parsed dict) and validate every item.
    P1.7.1: the capture console's format (``schema_version: 1`` + ``measurements:``, see abs_capref) is auto-detected and converted; the extra keyword
    arguments only matter for that format (session directory for the session_id check / marker lookup, run directory for trajectory range checks,
    ``verify_checksum`` for reference.yaml.sha256)."""
    if isinstance(path_or_obj, dict):
        d, src, fpath = path_or_obj, "<dict>", None
    else:
        p = Path(path_or_obj)
        if p.is_dir():                                                    # a capture session directory
            from . import abs_capref
            return abs_capref.load_capture_reference(p, verify_checksum=verify_checksum, run_dir=run_dir)
        txt = p.read_text()
        if p.suffix.lower() in (".yaml", ".yml"):
            import yaml
            d = yaml.safe_load(txt)
        else:
            d = json.loads(txt)
        src, fpath = str(p), p
    if isinstance(d, dict) and d.get("schema_version") == 1 and isinstance(d.get("measurements"), list) and "items" not in d and "references" not in d:
        from . import abs_capref
        return abs_capref.load_capture_reference(fpath if fpath is not None else d, verify_checksum=verify_checksum, session_dir=session_dir, run_dir=run_dir)
    fp = []
    if not isinstance(d, dict):
        raise ValueError("reference file must be a mapping with keys dataset_id, items")
    items_raw = d.get("items") or d.get("references") or []
    if not d.get("dataset_id"):
        fp.append("missing dataset_id")
    if not isinstance(items_raw, list) or not items_raw:
        fp.append("no reference items")
    items = [validate_item(_item_from_dict(x, i)) for i, x in enumerate(items_raw if isinstance(items_raw, list) else [])]
    ids = [i.id for i in items]
    for k in {x for x in ids if ids.count(x) > 1}:
        fp.append(f"duplicate item id '{k}'")
    meta = {k: v for k, v in d.items() if k not in ("items", "references")}
    meta["_source"] = src
    meta.setdefault("_format", "mapping")
    return ReferenceSet(str(d.get("dataset_id", "")), items, meta, fp)


def items_from_measurements(measurements, dataset_id="", default_pick_note="console measurement") -> ReferenceSet:
    """Console ``measurements.json`` -> reference items (only entries with ``reference_m``).  Entries with a reference but no
    parsable uncertainty/grade in ``reference_source`` are kept as *rejected* items so the report can say why."""
    if isinstance(measurements, (str, Path)):
        measurements = json.loads(Path(measurements).read_text())
    items = []
    for i, m in enumerate(measurements or []):
        if m.get("reference_m") is None:
            continue
        src = parse_reference_source(m.get("reference_source"))
        it = RefItem(id=str(m.get("id", f"m{i}")), type="distance_points", value=_num(m.get("reference_m")), u=_num(src.get("u")),
                     grade=str(src.get("grade", "D")), instrument=str(src.get("instrument", "") or ""),
                     notes=f"{default_pick_note} label={m.get('label', '')!r}; reference_source={m.get('reference_source')!r}",
                     params={"a_map": m.get("a"), "b_map": m.get("b"), "measurement_id": m.get("id"), "map_distance_m": m.get("distance_m")})
        if it.u is None and src.get("u_rel") is not None and it.value:
            it.u = src["u_rel"] * it.value
        items.append(validate_item(it))
    return ReferenceSet(dataset_id, items, {"_source": "measurements.json"})


def check_report(rs: ReferenceSet) -> dict:
    s = rs.summary()
    s["ok_for_absolute"] = bool(rs.usable) and not rs.file_problems
    cap = rs.meta.get("capture") or {}
    imp = rs.meta.get("capture_import") or {}
    if cap or imp:                       # P1.7.1: capture-console reference (direct or imported): what could not be used for scale evaluation, and why
        s["reference_format"] = rs.meta.get("_format", "mapping")
        s["capture"] = {"integrity": cap.get("integrity") or rs.meta.get("source_integrity"), "source_sha256": rs.meta.get("source_sha256"),
                        "skipped": cap.get("skipped", imp.get("skipped", [])),
                        "unlinked": cap.get("unlinked", imp.get("unlinked", [])) or [{"id": i.id, "reason": i.params.get("unlinked_reason")}
                                                                                      for i in rs.items if i.params.get("capture_unlinked")]}
    s["verdict"] = ("reference usable (best grade %s): absolute evaluation possible for item types %s" % (s["best_usable_grade"], sorted({i.type for i in rs.usable}))
                    if rs.usable else "NO usable reference (need grade A/B item with stated uncertainty) -> absolute accuracy NOT EVALUATED")
    return s


# ---------------------------------------------------------------------------------------------------------- template
TEMPLATE_PATH = Path(__file__).resolve().parents[2] / "config" / "p15_reference_template.yaml"


def template_text() -> str:
    return TEMPLATE_PATH.read_text() if TEMPLATE_PATH.exists() else "# template missing"
