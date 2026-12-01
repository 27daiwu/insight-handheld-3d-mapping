"""Independent reference measurements (tape / laser / total station ...) for absolute-accuracy validation (P1.6).

<session>/extras/reference/reference.yaml + reference.yaml.sha256 (sha256sum format; also listed in extras/SHA256SUMS). The delivered SHA256SUMS of the
recording is never touched; the reference is checked against its own checksum on every read. Saving keeps the previous version in extras/reference/history/.
Schema (version 1) - deliberately small:
  schema_version: 1
  session_id: <must equal the session>
  instrument: {name: ..., accuracy: "±1 mm"}            # optional
  measurements:
    - id: tape_A_B                  # unique
      kind: distance|length|height|plane_distance|coordinate|angle|custom
      value: 1234.5                 # number, or a list of numbers (coordinate: [x,y,z])
      unit: mm|cm|m|deg|rad
      uncertainty: 1.0              # 1-sigma (same unit), recommended
      method: "steel tape"          # recommended
      description: "wall corner A to corner B"
      markers: [1, 2]               # optional: markers.jsonl seq numbers this measurement refers to
      points: ["A", "B"]            # optional free names
      notes: ""                     # optional
Unknown keys are ignored here on purpose.  The mapping-side accuracy tools read the optional extension key
      map: {measurement_id: "m3"}   # console measurement id, or {a: [x,y,z], b: [x,y,z]} in VIO world metres (docs/DATA_CONTRACT.md section 8)
to link an item to the two map points it was measured between; items without such a link are recorded but not used for the scale evaluation."""
from __future__ import annotations

import hashlib
import os
import time
from pathlib import Path

import yaml

REF_DIR, REF_FILE, REF_SUM = "reference", "reference.yaml", "reference.yaml.sha256"          # under <session>/extras/
KINDS = ("distance", "length", "height", "plane_distance", "coordinate", "angle", "custom")
UNITS = ("mm", "cm", "m", "deg", "rad")
MAX_BYTES = 256 * 1024


def template(session_id: str, marker_seqs: list[int] | None = None) -> str:
    mk = f"\n    markers: {marker_seqs[:2]}" if marker_seqs and len(marker_seqs) >= 2 else ""
    return f"""# Independent reference measurements for session {session_id}
schema_version: 1
session_id: {session_id}
instrument:
  name: "steel tape"            # what you measured with
  accuracy: "±1 mm"
measurements:
  - id: example_A_B             # unique id, replace
    kind: distance              # distance | length | height | plane_distance | coordinate | angle | custom
    value: 1000.0               # number (coordinate: [x, y, z])
    unit: mm                    # mm | cm | m | deg | rad
    uncertainty: 1.0            # 1-sigma, same unit
    method: "steel tape"
    description: "from point A to point B"{mk}
"""


def validate(text: str, session_id: str) -> tuple[list[str], list[str], dict | None]:
    """-> (errors, warnings, parsed). Errors block saving."""
    errs, warns = [], []
    if len(text.encode()) > MAX_BYTES:
        return ["文件过大（>256 KB）"], [], None
    try:
        d = yaml.safe_load(text)
    except yaml.YAMLError as e:
        return [f"YAML 解析失败: {str(e).splitlines()[0]}"], [], None
    if not isinstance(d, dict):
        return ["顶层必须是 YAML 映射"], [], None
    if d.get("schema_version") != 1:
        errs.append("schema_version 必须为 1")
    if d.get("session_id") != session_id:
        errs.append(f"session_id 必须等于 {session_id}")
    ms = d.get("measurements")
    if not isinstance(ms, list) or not ms:
        errs.append("measurements 必须是非空列表")
        return errs, warns, d
    seen = set()
    for i, m in enumerate(ms, 1):
        tag = f"measurements[{i}]"
        if not isinstance(m, dict):
            errs.append(f"{tag} 必须是映射"); continue
        mid = m.get("id")
        if not isinstance(mid, str) or not mid.strip():
            errs.append(f"{tag}.id 必填（字符串）")
        elif mid in seen:
            errs.append(f"{tag}.id 重复: {mid}")
        seen.add(mid)
        if m.get("kind") not in KINDS:
            errs.append(f"{tag}.kind 必须是 {'/'.join(KINDS)}")
        v = m.get("value")
        vals = v if isinstance(v, list) else [v]
        if not vals or not all(isinstance(x, (int, float)) and not isinstance(x, bool) for x in vals):
            errs.append(f"{tag}.value 必须是数字（coordinate 可为数字列表）")
        if m.get("unit") not in UNITS:
            errs.append(f"{tag}.unit 必须是 {'/'.join(UNITS)}")
        u = m.get("uncertainty")
        if u is None:
            warns.append(f"{tag}.uncertainty 未填（建议填写 1-sigma 不确定度）")
        elif not isinstance(u, (int, float)) or isinstance(u, bool) or u < 0:
            errs.append(f"{tag}.uncertainty 必须是 ≥0 的数字")
        if not m.get("method"):
            warns.append(f"{tag}.method 未填")
        if "markers" in m and not (isinstance(m["markers"], list) and all(isinstance(x, int) for x in m["markers"])):
            errs.append(f"{tag}.markers 必须是整数列表（markers.jsonl 的 seq）")
    return errs, warns, d


def _sha(b: bytes) -> str:
    return hashlib.sha256(b).hexdigest()


def read(sdir: Path) -> dict:
    """{present, text, sha256, expected, ok, errors}: verifies reference.yaml against its own .sha256."""
    d = Path(sdir) / "extras" / REF_DIR
    f, s = d / REF_FILE, d / REF_SUM
    if not f.is_file():
        return {"present": False}
    data = f.read_bytes()
    out = {"present": True, "text": data.decode("utf-8", "replace"), "sha256": _sha(data), "expected": None, "ok": False, "errors": []}
    try:
        out["expected"] = s.read_text().split()[0]
    except (OSError, IndexError):
        out["errors"].append("缺少 reference.yaml.sha256")
    if out["expected"] and out["expected"] != out["sha256"]:
        out["errors"].append("reference.yaml 与保存时的 SHA256 不一致（文件被改动）")
    out["ok"] = bool(out["expected"]) and out["expected"] == out["sha256"]
    out["mtime"] = f.stat().st_mtime
    return out


def save(sdir: Path, text: str) -> dict:
    sdir = Path(sdir)
    errs, warns, _ = validate(text, sdir.name)
    if errs:
        raise ValueError("；".join(errs))
    from . import extras
    d = extras.dir_of(sdir, True) / REF_DIR
    d.mkdir(exist_ok=True)
    f, s = d / REF_FILE, d / REF_SUM
    if f.is_file():                                              # keep the previous version
        h = d / "history"
        h.mkdir(exist_ok=True)
        dest = h / f"reference.{time.strftime('%Y%m%dT%H%M%S')}.yaml"
        n = 1
        while dest.exists():
            dest = h / f"reference.{time.strftime('%Y%m%dT%H%M%S')}-{n}.yaml"
            n += 1
        os.replace(f, dest)
    data = text.encode("utf-8")
    tmp = d / (REF_FILE + ".tmp")
    tmp.write_bytes(data)
    os.replace(tmp, f)
    (d / (REF_SUM + ".tmp")).write_text(f"{_sha(data)}  {REF_FILE}\n")
    os.replace(d / (REF_SUM + ".tmp"), s)
    with extras.lock(sdir):
        extras.refresh_sums(sdir)
    return {"sha256": _sha(data), "warnings": warns, "bytes": len(data)}
