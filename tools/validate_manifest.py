#!/usr/bin/env python3
"""Validate a recorded Session against the project protocol (docs/DATA_CONTRACT.md, schemas/session_manifest.schema.json,
config/insight9_topics.yaml).  Read-only: nothing is ever written into the session.

Usage:
  tools/validate_manifest.py [--json] [--no-sha] [--no-extras] <session_dir | manifest.json> [...]
  tools/validate_manifest.py --check-profile      # config/insight9_topics.yaml vs capture/config/topics_v2.1.5.yaml (drift report)

Checks (level: ERROR makes the session INVALID, WARN is reported, INFO is informational):
  schema     manifest.json against schemas/session_manifest.schema.json
  layout     directory name == session_id, bag/ (metadata.yaml, files and sizes as in the manifest), contract/ snapshot hashes
  delivery   SHA256SUMS (every listed file verified), quality_report.json status, delivery.json status
  profile    required roles of config/insight9_topics.yaml present with messages, names / types as expected
  extras     optional extras/: SHA256SUMS, markers.jsonl, reference/reference.yaml (+ .sha256, schema version 1)
`jsonschema` is used if installed; otherwise a built-in validator for the schema subset used here (no dependency needed).
Exit code: 0 = VALID (possibly with warnings), 1 = INVALID, 2 = usage / unreadable.  `mapping_ready` in --json output = usable by the
reconstruction (status complete, no ERROR)."""
from __future__ import annotations

import hashlib
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SCHEMA = ROOT / "schemas" / "session_manifest.schema.json"
PROFILE = ROOT / "config" / "insight9_topics.yaml"
KNOWN_SCHEMA_VERSIONS = ("0.3-draft",)
REF_KINDS = ("distance", "length", "height", "plane_distance", "coordinate", "angle", "custom")
REF_UNITS = ("mm", "cm", "m", "deg", "rad")


# ---------------------------------------------------------------------------------------------- mini JSON-schema validator
def _type_ok(v, t):
    return {"object": isinstance(v, dict), "array": isinstance(v, list), "string": isinstance(v, str), "boolean": isinstance(v, bool),
            "integer": isinstance(v, int) and not isinstance(v, bool), "null": v is None,
            "number": isinstance(v, (int, float)) and not isinstance(v, bool)}.get(t, True)


def mini_validate(v, s, path="") -> list[tuple[str, str]]:
    """Subset of JSON Schema 2020-12: type, enum, const, required, properties, additionalProperties(schema), items, minItems, minimum, pattern."""
    out = []
    here = path or "<root>"
    if "type" in s:
        ts = s["type"] if isinstance(s["type"], list) else [s["type"]]
        if not any(_type_ok(v, t) for t in ts):
            return [(here, f"{type(v).__name__} is not of type {'/'.join(ts)}")]
    if "enum" in s and v not in s["enum"]:
        out.append((here, f"{v!r} is not one of {s['enum']}"))
    if "const" in s and v != s["const"]:
        out.append((here, f"{v!r} != {s['const']!r}"))
    if isinstance(v, str) and "pattern" in s and not re.search(s["pattern"], v):
        out.append((here, f"{v!r} does not match {s['pattern']!r}"))
    if isinstance(v, (int, float)) and not isinstance(v, bool) and "minimum" in s and v < s["minimum"]:
        out.append((here, f"{v} < minimum {s['minimum']}"))
    if isinstance(v, dict):
        for k in s.get("required", []):
            if k not in v:
                out.append((here, f"'{k}' is a required property"))
        props = s.get("properties", {})
        for k, sub in props.items():
            if k in v:
                out += mini_validate(v[k], sub, f"{path}/{k}")
        ap = s.get("additionalProperties")
        if isinstance(ap, dict):
            for k, x in v.items():
                if k not in props:
                    out += mini_validate(x, ap, f"{path}/{k}")
    if isinstance(v, list):
        if "minItems" in s and len(v) < s["minItems"]:
            out.append((here, f"has {len(v)} items, minimum {s['minItems']}"))
        if "items" in s:
            for i, x in enumerate(v):
                out += mini_validate(x, s["items"], f"{path}/{i}")
    return out


def schema_errors(manifest: dict) -> tuple[list[tuple[str, str]], str]:
    schema = json.loads(SCHEMA.read_text())
    try:
        import jsonschema
        errs = sorted(jsonschema.Draft202012Validator(schema).iter_errors(manifest), key=lambda e: list(map(str, e.path)))
        return [("/".join(map(str, e.path)) or "<root>", e.message) for e in errs], "jsonschema"
    except ImportError:
        return mini_validate(manifest, schema), "builtin"


# ---------------------------------------------------------------------------------------------- helpers
def _sha(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 22), b""):
            h.update(b)
    return h.hexdigest()


def _jload(p: Path):
    try:
        return json.loads(p.read_text())
    except (OSError, ValueError):
        return None


def verify_sums(base: Path, sums: Path) -> tuple[int, list[str]]:
    """sha256sum -c semantics on `sums` (paths relative to `base`). -> (n_ok, problems)"""
    ok, bad = 0, []
    for ln, line in enumerate(sums.read_text().splitlines(), 1):
        if not line.strip():
            continue
        m = re.match(r"^([0-9a-f]{64})\s+\*?(.+)$", line)
        if not m:
            bad.append(f"line {ln}: not in sha256sum format")
            continue
        f = base / m.group(2)
        if not f.is_file():
            bad.append(f"{m.group(2)}: missing")
        elif _sha(f) != m.group(1):
            bad.append(f"{m.group(2)}: checksum mismatch")
        else:
            ok += 1
    return ok, bad


class Report:
    def __init__(self, name):
        self.name, self.items = name, []

    def add(self, level, code, msg, where=""):
        self.items.append({"level": level, "code": code, "where": where, "msg": msg})

    @property
    def errors(self): return [i for i in self.items if i["level"] == "ERROR"]

    @property
    def warnings(self): return [i for i in self.items if i["level"] == "WARN"]


# ---------------------------------------------------------------------------------------------- checks
def check_session(p: Path, sha=True, extras=True) -> dict:
    p = Path(p)
    sd = p.parent if p.is_file() else p
    r = Report(sd.name)
    mf = p if p.is_file() else sd / "manifest.json"
    res = {"session": sd.name, "path": str(sd), "mapping_ready": False, "status": None, "schema_version": None, "validator": None}
    m = _jload(mf)
    if not isinstance(m, dict):
        r.add("ERROR", "manifest.unreadable", f"cannot read {mf}")
        return _finish(res, r)
    res["status"], res["schema_version"] = m.get("status"), m.get("schema_version")

    # schema
    errs, how = schema_errors(m)
    res["validator"] = how
    for where, msg in errs:
        r.add("ERROR", "schema", msg, where)
    if m.get("schema_version") not in KNOWN_SCHEMA_VERSIONS:
        r.add("WARN", "schema.version", f"schema_version {m.get('schema_version')!r} is not one of the known versions {KNOWN_SCHEMA_VERSIONS}")
    if m.get("status") != "complete":
        r.add("ERROR" if m.get("status") in ("recording", "finalize_failed", "stopped_abnormal") else "WARN", "manifest.status",
              f"status is {m.get('status')!r}: reconstruction accepts only 'complete' sessions (a 'recovered' one only after review)")

    # layout
    if p.is_dir() and m.get("session_id") != sd.name:
        r.add("ERROR", "layout.session_id", f"session_id {m.get('session_id')!r} != directory name {sd.name!r}")
    if p.is_file():
        return _finish(res, r)                      # a bare manifest: nothing else to check
    bag = sd / "bag"
    if not bag.is_dir():
        r.add("ERROR", "layout.bag", "bag/ is missing")
    else:
        if not (bag / "metadata.yaml").is_file():
            r.add("ERROR", "layout.metadata", "bag/metadata.yaml is missing (run `insight-capture inspect --repair`)")
        for f in (m.get("bag") or {}).get("files", []) or []:
            fp = bag / f.get("name", "?")
            if not fp.is_file():
                r.add("ERROR", "layout.bagfile", f"{f.get('name')} listed in the manifest is missing", "bag")
            elif fp.stat().st_size != f.get("size"):
                r.add("ERROR", "layout.bagsize", f"{f.get('name')}: {fp.stat().st_size} bytes on disk, {f.get('size')} in the manifest", "bag")
        stor = (m.get("bag") or {}).get("storage")
        exts = {".db3": "sqlite3", ".mcap": "mcap"}
        found = {exts[x.suffix] for x in bag.iterdir() if x.suffix in exts}
        if stor and found and stor not in found:
            r.add("ERROR", "layout.storage", f"manifest says {stor} but bag/ contains {sorted(found)}")
    snap = (m.get("contract_snapshot") or {}).get("files") or {}
    for name, info in snap.items():
        f = sd / "contract" / name
        if not f.is_file():
            r.add("WARN", "layout.contract", f"contract/{name} listed in the manifest is missing")
        elif _sha(f) != info.get("sha256"):
            r.add("ERROR", "layout.contract", f"contract/{name} does not match manifest.contract_snapshot")

    # delivery
    q = _jload(sd / "quality_report.json")
    d = _jload(sd / "delivery.json")
    if q is None:
        r.add("WARN", "delivery.quality", "quality_report.json missing (run `insight-capture deliver`)")
    else:
        res["quality"] = q.get("status")
        if q.get("status") == "fail":
            r.add("ERROR", "delivery.quality", "quality_report.json status is fail")
        elif q.get("status") == "warn":
            r.add("INFO", "delivery.quality", f"quality_report.json status is warn ({len(q.get('findings') or [])} findings)")
    if d is None:
        r.add("WARN", "delivery.delivery", "delivery.json missing")
    elif d.get("status") != "complete" or d.get("verify_ok") is False:
        r.add("ERROR", "delivery.delivery", f"delivery.json: status={d.get('status')!r} verify_ok={d.get('verify_ok')!r}")
    sums = sd / "SHA256SUMS"
    if not sums.is_file():
        r.add("ERROR", "delivery.sums", "SHA256SUMS missing")
    elif sha:
        n, bad = verify_sums(sd, sums)
        res["sha256_files_ok"] = n
        for b in bad:
            r.add("ERROR", "delivery.sha256", b)
    else:
        r.add("INFO", "delivery.sha256", "checksum verification skipped (--no-sha)")

    # topic profile
    _profile_checks(m, r)

    # extras
    if extras and (sd / "extras").is_dir():
        _extras_checks(sd, r, sha)
    elif not (sd / "extras").is_dir():
        r.add("INFO", "extras.absent", "no extras/ directory (sessions recorded before capture V1.2 have none; no reference measurements, no event markers)")
    return _finish(res, r)


def _profile_checks(m: dict, r: Report):
    try:
        import yaml
        prof = yaml.safe_load(PROFILE.read_text())
    except Exception as e:                                              # noqa: BLE001
        r.add("WARN", "profile.unavailable", f"cannot load {PROFILE.name}: {type(e).__name__}: {e}")
        return
    topics = {}
    for t in m.get("topics") or []:
        topics.setdefault(t.get("role"), []).append(t)
    for role, spec in prof["roles"].items():
        got = [t for t in topics.get(role, []) if t.get("name") == spec["name"]] or topics.get(role, [])
        if not got:
            r.add("ERROR" if spec["required"] else "WARN", "profile.missing", f"role {role} ({spec['name']}) not recorded", "topics")
            continue
        t = got[0]
        if not t.get("count"):
            r.add("ERROR" if spec["required"] else "WARN", "profile.empty", f"role {role}: 0 messages", "topics")
        if t.get("name") != spec["name"]:
            r.add("WARN", "profile.name", f"role {role}: topic {t.get('name')} (profile: {spec['name']})", "topics")
        if t.get("type") != spec["type"]:
            r.add("ERROR", "profile.type", f"role {role}: type {t.get('type')} (profile: {spec['type']})", "topics")
        if spec.get("frame_id") and t.get("frame_id") not in (None, spec["frame_id"]):
            r.add("WARN", "profile.frame", f"role {role}: frame_id {t.get('frame_id')} (profile: {spec['frame_id']})", "topics")
    ts = prof.get("tf_static") or {}
    if ts.get("required") and not any(t.get("name") == ts["name"] and t.get("count") for t in m.get("topics") or []):
        r.add("ERROR", "profile.tf_static", f"{ts['name']} not recorded", "topics")
    known = set(prof["roles"]) | {"tf_static", "extra"}
    for role in topics:
        if role not in known:
            r.add("INFO", "profile.role", f"role {role!r} is not in the profile")
    vio_img = [t for t in topics.get("extra", []) if t.get("name", "").endswith("/vio_image")]
    if not vio_img:
        r.add("INFO", "profile.vio_image", "no vio_image extra topic: reconstruction falls back to vio_100hz interpolation")


def _extras_checks(sd: Path, r: Report, sha: bool):
    ex = sd / "extras"
    sums = ex / "SHA256SUMS"
    if not sums.is_file():
        r.add("WARN", "extras.sums", "extras/SHA256SUMS missing")
    elif sha:
        n, bad = verify_sums(ex, sums)
        for b in bad:
            r.add("ERROR", "extras.sha256", b, "extras")
    mk = ex / "markers.jsonl"
    if mk.is_file():
        n = 0
        for i, line in enumerate(mk.read_text(encoding="utf-8").splitlines(), 1):
            if not line.strip():
                continue
            try:
                rec = json.loads(line)
                assert isinstance(rec.get("seq"), int) and "host_wall_ns" in rec
                n += 1
            except Exception:                                           # noqa: BLE001
                r.add("ERROR", "extras.markers", f"markers.jsonl line {i} is not a valid marker record", "extras")
        r.add("INFO", "extras.markers", f"{n} event markers")
    ref = ex / "reference" / "reference.yaml"
    if ref.is_file():
        for msg in reference_problems(ref, sd.name, sha):
            r.add("ERROR" if msg.startswith("!") else "WARN", "extras.reference", msg.lstrip("!"), "extras/reference")


def reference_problems(ref: Path, session_id: str, check_sum=True) -> list[str]:
    """Structure of extras/reference/reference.yaml (schema_version 1, see capture/insight_capture/reference.py). '!' prefix = error."""
    out = []
    data = ref.read_bytes()
    if check_sum:
        sf = ref.with_name(ref.name + ".sha256")
        try:
            exp = sf.read_text().split()[0]
            if exp != hashlib.sha256(data).hexdigest():
                out.append("!reference.yaml does not match reference.yaml.sha256 (file was modified outside the console)")
        except (OSError, IndexError):
            out.append("!reference.yaml.sha256 missing")
    try:
        import yaml
        d = yaml.safe_load(data)
    except Exception as e:                                              # noqa: BLE001
        return out + [f"!reference.yaml cannot be parsed: {type(e).__name__}"]
    if not isinstance(d, dict) or d.get("schema_version") != 1:
        return out + ["!reference.yaml: schema_version must be 1"]
    if d.get("session_id") != session_id:
        out.append(f"!reference.yaml: session_id {d.get('session_id')!r} != {session_id!r}")
    ms = d.get("measurements")
    if not isinstance(ms, list) or not ms:
        return out + ["!reference.yaml: measurements must be a non-empty list"]
    seen = set()
    for i, x in enumerate(ms, 1):
        if not isinstance(x, dict):
            out.append(f"!measurements[{i}] is not a mapping")
            continue
        if not isinstance(x.get("id"), str) or x["id"] in seen:
            out.append(f"!measurements[{i}].id missing or duplicated")
        seen.add(x.get("id"))
        if x.get("kind") not in REF_KINDS:
            out.append(f"!measurements[{i}].kind must be one of {'/'.join(REF_KINDS)}")
        if x.get("unit") not in REF_UNITS:
            out.append(f"!measurements[{i}].unit must be one of {'/'.join(REF_UNITS)}")
        v = x.get("value")
        if not all(isinstance(a, (int, float)) and not isinstance(a, bool) for a in (v if isinstance(v, list) else [v])):
            out.append(f"!measurements[{i}].value must be a number")
        if x.get("uncertainty") is None:
            out.append(f"measurements[{i}].uncertainty not given: the item cannot be used as an absolute reference")
    return out


def _finish(res: dict, r: Report) -> dict:
    res["errors"], res["warnings"] = len(r.errors), len(r.warnings)
    res["findings"] = r.items
    res["valid"] = not r.errors
    res["mapping_ready"] = res["valid"] and res.get("status") == "complete"
    return res


def check_profile() -> list[str]:
    """Drift between the protocol profile (this repo's config/insight9_topics.yaml) and the capture profile it was extracted from."""
    import yaml
    root = yaml.safe_load(PROFILE.read_text())
    cap = yaml.safe_load((ROOT / "capture" / "config" / "topics_v2.1.5.yaml").read_text())
    out = []
    for role, spec in root["roles"].items():
        c = cap["roles"].get(role)
        m = ((cap.get("spec") or {}).get("roles", {}).get(role) or {}).get("measured") or {}
        if c is None:
            out.append(f"{role}: not in the capture profile")
            continue
        for k, a, b in (("name", spec["name"], m.get("topic")), ("type", spec["type"], m.get("type")), ("nominal_hz", spec["nominal_hz"], m.get("nominal_hz")),
                        ("frame_id", spec["frame_id"], m.get("frame_id")), ("required", spec["required"], bool(c.get("required"))),
                        ("verified", spec["verified"], bool((c.get("verification") or {}).get("verified")))):
            if a != b:
                out.append(f"{role}.{k}: protocol profile {a!r} != capture profile {b!r}")
    gt = (cap.get("global_topics") or {}).get("tf_static") or {}
    if root["tf_static"]["name"] != gt.get("name") or root["tf_static"]["required"] != bool(gt.get("required")):
        out.append("tf_static differs from the capture profile")
    return out


def main(argv=None) -> int:
    a = list(sys.argv[1:] if argv is None else argv)
    if "--check-profile" in a:
        drift = check_profile()
        print("\n".join(drift) if drift else "profile in sync with capture/config/topics_v2.1.5.yaml")
        return 1 if drift else 0
    flags = {x for x in a if x.startswith("--")}
    paths = [x for x in a if not x.startswith("--")]
    if not paths or "--help" in flags or "-h" in a or flags - {"--json", "--no-sha", "--no-extras"}:
        print(__doc__)
        return 2
    results = [check_session(Path(p).expanduser(), sha="--no-sha" not in flags, extras="--no-extras" not in flags) for p in paths]
    if "--json" in flags:
        print(json.dumps(results if len(results) > 1 else results[0], indent=1, ensure_ascii=False))
    else:
        for r in results:
            print(f"== {r['session']}  status={r['status']}  schema_version={r['schema_version']}  validator={r['validator']}")
            for i in r["findings"]:
                if i["level"] != "INFO" or len(results) == 1:
                    print(f"  {i['level']:5} {i['code']:22} {i['where'] + ': ' if i['where'] else ''}{i['msg']}")
            print(f"  -> {'VALID' if r['valid'] else 'INVALID'}  errors={r['errors']} warnings={r['warnings']}  mapping_ready={r['mapping_ready']}")
    return 0 if all(r["valid"] for r in results) else 1


if __name__ == "__main__":
    sys.exit(main())
