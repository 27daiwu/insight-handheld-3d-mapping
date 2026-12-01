"""P1.5 D — report generator (Markdown / JSON / HTML) with the verdict-wording rules enforced in code.

Wording rules (also in docs/P15_ABSOLUTE_ACCURACY.md):
 W1  The absolute section is always present.  Without a reference of grade A/B with stated uncertainty it contains the single bold line
     **NOT EVALUATED – no independent reference** plus the list of what is missing.  No absolute number may appear anywhere else.
 W2  Every number in the self-consistency section is labelled grade C ("consistency only"); the words accuracy / accurate / 精度 / absolute error
     may not be used there except in negated form (not / NOT / 非).  ``lint_wording`` checks this and the report refuses to build otherwise.
 W3  An absolute statement carries: n items, grade, 1-sigma / 95 % CI, what the reference covered (lengths, directions, ranges) and the verdict level
     (INDICATIVE / EVALUATED).  INDICATIVE statements never say "the map is ...", only "item X differs by ...".
 W4  Grade D remarks are listed as rejected; no error against them is computed.
"""
from __future__ import annotations

import html
import json
import re
import time
from pathlib import Path
from typing import Optional

from . import abs_selfcheck as sc

TOOL_VERSION = "p15.absacc 1.0"
NOT_EVALUATED = "**NOT EVALUATED – no independent reference**"
GRADE_TABLE = [
    ("A", "independent traceable reference (laser distance meter, calibrated tape, surveyed targets, known-size fiducial board, total station, mocap) with stated 1σ", "absolute accuracy may be stated"),
    ("B", "known-dimension object / architectural dimension measured by the user with a tape (stated 1σ ≤ 1 %)", "absolute accuracy may be stated (with the larger uncertainty)"),
    ("C", "cross-sensor / cross-method consistency (SGBM vs native depth, VIO vs visual, loop closure, plane thickness, theory curves)", "consistency only – never accuracy"),
    ("D", "user estimate / recollection / nominal catalogue value", "REJECTED as reference; no error computed"),
]
_FORBIDDEN = re.compile(r"(accuracy|accurate|absolute error|绝对精度|绝对误差|精度)", re.I)
_NEG = re.compile(r"(not|no|non|NOT|非|不是|无|never|without)\W{0,12}$", re.I)


def lint_wording(selfcheck_text: str) -> list:
    """Return the offending fragments if the self-consistency text uses accuracy words in a non-negated way."""
    bad = []
    for m in _FORBIDDEN.finditer(selfcheck_text):
        pre = selfcheck_text[max(0, m.start() - 24):m.start()]
        if _NEG.search(pre):
            continue
        bad.append(selfcheck_text[max(0, m.start() - 30):m.end() + 20].replace("\n", " "))
    return bad


def missing_reference_list(refs_summary: Optional[dict], have_scale: bool, have_depth: bool) -> list:
    m = []
    if not have_scale:
        m.append("no grade A/B LENGTH reference (laser/tape-measured distance between two identifiable map points, scale bar, tape-measured object) → map scale cannot be tested")
    if not have_depth:
        m.append("no known-size fiducial board with measured print size and no laser sensor-to-plane distance with timestamp → native depth bias cannot be tested")
    m.append("no grade A/B reference items for trajectory length / closed-loop return (only needed for drift statements)")
    if refs_summary and refs_summary.get("rejected"):
        m.append("%d item(s) in the reference file were rejected (see reference check)" % len(refs_summary["rejected"]))
    return m


def _f(x, nd=2):
    return "–" if x is None or (isinstance(x, float) and x != x) else f"{x:.{nd}f}"


def build_report(dataset_id: str, selfcheck: Optional[dict] = None, refs_summary: Optional[dict] = None, scale: Optional[dict] = None, depth: Optional[dict] = None,
                 plane: Optional[list] = None, fiducial: Optional[dict] = None, theory: Optional[dict] = None, figures: Optional[dict] = None, extra: Optional[dict] = None) -> dict:
    """Assemble report dict {markdown, json, html}."""
    figures = figures or {}
    scale_ok = bool(scale) and scale.get("level") in ("EVALUATED", "INDICATIVE")
    depth_ok = bool(depth) and bool(depth.get("by_range")) or bool(plane) and any(p.get("ok") for p in (plane or []))
    L = []
    L.append(f"# Absolute-accuracy report — {dataset_id}")
    L.append(f"_generated {time.strftime('%Y-%m-%d %H:%M:%S')} by {TOOL_VERSION}_\n")
    # verdict ------------------------------------------------------------------------------------------------
    if scale and scale.get("level") == "EVALUATED":
        v_scale = "EVALUATED – " + scale["statement"]
    elif scale and scale.get("level") == "INDICATIVE":
        v_scale = "INDICATIVE ONLY – " + scale["statement"]
    else:
        v_scale = NOT_EVALUATED + " (map scale)"
    if depth and depth.get("by_range"):
        v_depth = "EVALUATED (grade %s) – %s" % (depth.get("grade"), depth["statement"])
    elif plane and any(p.get("ok") for p in plane):
        v_depth = "INDICATIVE (laser plane distance, single station each) – " + "; ".join(
            f"z_ref {p['z_ref_m']:.3f} m: bias {p['bias_mm']:+.1f} ± {p['u_total_mm']:.1f} mm (1σ)" for p in plane if p.get("ok"))
    else:
        v_depth = NOT_EVALUATED + " (native depth)"
    L.append("## 1. Verdict\n")
    L.append(f"- **Map scale:** {v_scale}")
    L.append(f"- **Native depth:** {v_depth}")
    L.append("- **Everything in section 5 is self-consistency (grade C) and says nothing about absolute accuracy.**\n")
    # grade table ---------------------------------------------------------------------------------------------
    L.append("## 2. Evidence grades\n")
    L.append("| grade | meaning | what may be claimed |\n|---|---|---|")
    for g, m, c in GRADE_TABLE:
        L.append(f"| {g} | {m} | {c} |")
    if refs_summary:
        gc = refs_summary.get("grade_counts_effective", {})
        L.append("\nThis dataset: " + ", ".join(f"{k}={gc.get(k, 0)}" for k in "ABCD") + f" reference item(s); usable (A/B with 1σ): {refs_summary.get('n_usable', 0)}.")
    else:
        L.append("\nThis dataset: no reference file supplied → 0 usable reference items.")
    L.append("")
    # absolute section -----------------------------------------------------------------------------------------
    L.append("## 3. Absolute accuracy (independent reference required)\n")
    have_abs = scale_ok or depth_ok or bool(fiducial and fiducial.get("ok"))
    if not have_abs:
        L.append(NOT_EVALUATED + "\n")
        L.append("Missing:")
        for x in missing_reference_list(refs_summary, scale_ok, depth_ok):
            L.append(f"- {x}")
        L.append("")
    if refs_summary and refs_summary.get("rejected"):
        L.append("### 3.0 Rejected / unusable reference items\n")
        L.append("| id | claimed → effective | reasons |\n|---|---|---|")
        for r in refs_summary["rejected"]:
            L.append(f"| {r['id']} | {r['claimed']} → {r['effective']} | {'; '.join(r['reasons'])[:300]} |")
        L.append("")
    if scale and scale.get("n_items_total"):
        L.append("### 3.1 Map scale\n")
        L.append(f"Level: **{scale['level']}**, evidence grade: **{scale.get('grade')}**, informative items n={scale.get('n_informative')}.\n")
        L.append("| item | grade | map length (m) | reference (m) ±1σ (mm) | picking σ (mm) | residual (mm) | residual (%) ± (%) | z |\n|---|---|---|---|---|---|---|---|")
        for x in scale["items"]:
            L.append(f"| {x['id']} | {x['grade']} | {x['map_m']:.4f} | {x['ref_m']:.4f} ± {x['u_ref_m'] * 1e3:.1f} | {x['sigma_pick_m'] * 1e3:.1f} | {x['residual_mm']:+.1f} | "
                     f"{x['residual_pct']:+.2f} ± {x['u_ratio_rel'] * 100:.2f} | {x['z']:+.2f} |")
        if "aggregate" in scale and scale["level"] == "EVALUATED":
            a = scale["aggregate"]
            L.append(f"\n**Aggregate:** map/reference − 1 = **{a['scale_error_pct']:+.2f} %**, 1σ {a['u_pct']:.2f} %, 95 % CI [{a['ci_pct'][0]:+.2f}, {a['ci_pct'][1]:+.2f}] % "
                     f"(t={a['t_crit']:.2f}, dof={a['dof']}, χ²={a['chi2']:.1f}, Birge×{a['birge_ratio']:.2f}). Correction factor to apply to map: {a['correction_factor_s']:.4f}.")
            vt = scale.get("verdict_vs_target")
            if vt:
                L.append(f"Target ±{vt['target_pct']:.2f} %: **{vt['result']}**.")
        L.append("\n" + scale["statement"] + "\n")
        an = scale.get("anisotropy", {})
        L.append(f"Anisotropy: {an.get('note', '')}")
        ld = scale.get("length_dependence", {})
        if ld.get("assessable"):
            L.append(f"Length dependence: offset {ld['offset_mm']:+.1f} ± {ld['u_offset_mm']:.1f} mm, slope {ld['slope_ratio']:.4f} ± {ld['u_slope']:.4f}.")
        else:
            L.append(f"Length dependence: not assessable ({ld.get('note')}).")
        L.append("")
    if fiducial and fiducial.get("ok"):
        L.append("### 3.2 Map-level scale from fiducial\n")
        L.append(f"Marker edge in the map: h={fiducial['edge_h_m']['median']:.4f} m, v={fiducial['edge_v_m']['median']:.4f} m over {fiducial['n_frames']} frames "
                 f"(map plane noise {fiducial['plane_noise_m'] * 1e3:.1f} mm). Included in 3.1 as scale_bar items. {fiducial['note']}\n")
    if depth and depth.get("by_range"):
        L.append("### 3.3 Native depth vs fiducial board\n")
        L.append(f"Grade **{depth['grade']}**, frames {depth['n_frames']}, stations {depth.get('stations_total')}.\n")
        L.append("| range (m) | frames/stations | bias (mm) | 1σ total (mm) | 95 % CI (mm) | bias (%) | RMS (mm) | MAD (mm) | u_ref (mm) | u_stat (mm) | implied disparity offset (px) | significant |\n|---|---|---|---|---|---|---|---|---|---|---|---|")
        for b in depth["by_range"]:
            ci = b.get("ci95_mm")
            L.append(f"| {b['range_m'][0]:.2f}–{b['range_m'][1]:.2f} | {b['n_frames']}/{b['n_stations']} | {b['bias_mm']:+.1f} | {_f(b['u_total_mm'], 1)} | "
                     f"{('%.1f..%.1f' % tuple(ci)) if ci else '–'} | {b['bias_pct']:+.2f} | {b['rms_mm']:.1f} | {b['mad_mm']:.1f} | {_f(b['u_ref_mm'], 1)} | {_f(b['u_stat_mm'], 1)} | "
                     f"{_f(b.get('implied_disparity_offset_px'), 3)} | {'yes' if b.get('significant') else 'no'} |")
        L.append("\n" + depth["statement"] + "\n")
        if depth.get("by_incidence_deg"):
            L.append("Bias vs incidence (pooled over ranges): " + "; ".join(f"{x['incidence_deg'][0]:.0f}–{x['incidence_deg'][1]:.0f}°: {x['bias_mm']:+.1f} mm" for x in depth["by_incidence_deg"]))
        if depth.get("by_radius_px"):
            L.append("Bias vs image radius (pooled): " + "; ".join(f"{x['radius_px'][0]:.0f}–{x['radius_px'][1]:.0f}px: {x['bias_mm']:+.1f} mm" for x in depth["by_radius_px"]))
        L.append("")
    if plane:
        L.append("### 3.4 Native depth vs laser plane distance\n")
        for p in plane:
            if p.get("ok"):
                L.append(f"- z_ref {p['z_ref_m']:.3f} m, depth {p['z_depth_m']:.3f} m: bias {p['bias_mm']:+.1f} ± {p['u_total_mm']:.1f} mm ({p['bias_pct']:+.2f} %), wall tilt {p['wall_tilt_deg']:.1f}°, frames {p['n_frames']}. {p['note']}")
        L.append("")
    if figures.get("depth_plot"):
        L.append(f"![depth vs board]({figures['depth_plot']})\n")
    # uncertainty statement ------------------------------------------------------------------------------------
    L.append("## 4. Uncertainty statement\n")
    L.append("- All ± values are 1σ unless 'CI' is stated. Reference uncertainty and picking/measurement uncertainty are propagated; items are assumed independent unless 'u_sys_rel' is given.")
    L.append("- Assumed (not measured) inputs: picking σ per map endpoint = √((voxel/√12)² + local plane-fit σ² + click²); intrinsics f 0.2 %, principal point 0.5 px, "
             "corner localisation 0.25 px (marker) / 0.15 px (checker), detector corner bias 0.15 px. See each table's 'u_components'.")
    L.append("- With fewer than 3 independent items/stations no confidence statement about the whole map/range is made.\n")
    # self-consistency --------------------------------------------------------------------------------------------
    sc_lines = []
    if selfcheck:
        sc_lines.append(f"## 5. {sc.SECTION_TITLE}\n")
        sc_lines.append("> " + sc.BANNER + "\n")
        sc_lines.append("| metric | value | unit | grade | meaning | effect of a uniform map scale error |\n|---|---|---|---|---|---|")
        for m in selfcheck["metrics"]:
            v = m["value"]
            sc_lines.append(f"| {m['name']} | {v:.4g} | {m['unit']} | {m['grade']} (consistency only) | {m.get('meaning', '')} | {m.get('invariance', '')} |")
        if selfcheck.get("sgbm_vs_native"):
            s = selfcheck["sgbm_vs_native"]
            sc_lines.append("\n**native depth vs SGBM (same IR pair, same calibration) — grade C, consistency only**\n")
            sc_lines.append("| range (m) | frames | disparity offset native−SGBM (px) | depth ratio native/SGBM − 1 (%) |\n|---|---|---|---|")
            for r in s["by_range"]:
                sc_lines.append(f"| {r['range_m'][0]:.1f}–{r['range_m'][1]:.1f} | {r['frames']} | {r['disparity_offset_native_minus_sgbm_px']:+.3f} | {r['depth_ratio_native_over_sgbm_minus1_pct']:+.2f}{'' if r.get('informative', True) else ' (gross disagreement > 2 px: SGBM or native failed here, e.g. textureless wall; row not informative)'} |")
            sc_lines.append("\nBoth depths use the same f and baseline: a common calibration error cancels, and SGBM itself is not a reference.")
        if selfcheck.get("d_items"):
            sc_lines.append("\n**Grade D remarks (rejected, no error computed):**")
            for d in selfcheck["d_items"]:
                sc_lines.append(f"- “{d['remark']}” → {d['status']}." + (f" (Context only: {d['context_only']}.)" if d.get("context_only") else ""))
        for n in selfcheck.get("notes", []):
            sc_lines.append(f"- note: {n}")
        bad = lint_wording("\n".join(sc_lines).replace(sc.SECTION_TITLE, "").replace(sc.BANNER, ""))
        if bad:
            raise ValueError("wording rule W2 violated in self-consistency section: " + " | ".join(bad))
        L += sc_lines + [""]
    if theory:
        L.append("## 6. Theoretical native-depth error budget (grade C — theory, not a measurement)\n")
        L.append(f"f·B = {theory['fB_m_px']:.2f} m·px.  σ_z = z²·σ_d/(f·B); a disparity offset δ gives a bias z²·δ/(f·B).\n")
        zs = theory["z_m"]
        idx = [i for i, z in enumerate(zs) if any(abs(z - q) < 0.04 for q in (0.5, 1.0, 2.0, 3.0, 4.0))]
        hdr = ["z (m)"] + list(theory["sigma_z_mm"]) + list(theory["bias_from_disparity_offset_mm"])
        L.append("| " + " | ".join(hdr) + " |\n|" + "---|" * len(hdr))
        for i in idx:
            L.append("| " + " | ".join([f"{zs[i]:.2f}"] + [f"{v[i]:.1f} mm" for v in theory["sigma_z_mm"].values()] + [f"{v[i]:.1f} mm" for v in theory["bias_from_disparity_offset_mm"].values()]) + " |")
        L.append("\n" + theory["note"] + "\n")
        if figures.get("theory_plot"):
            L.append(f"![theory]({figures['theory_plot']})\n")
    L.append("## 7. Wording rules\n")
    L.append("W1 absolute section always present; without grade A/B reference it reads **NOT EVALUATED**. W2 self-consistency numbers are grade C and never called accuracy. "
             "W3 absolute statements carry n, grade, 1σ/95 % CI, coverage and level (INDICATIVE/EVALUATED). W4 grade D remarks are rejected, no error is computed.")
    md = "\n".join(L) + "\n"
    js = {"tool": TOOL_VERSION, "dataset_id": dataset_id, "verdict": {"scale": v_scale, "depth": v_depth},
          "absolute_evaluated": bool(have_abs), "references": refs_summary, "scale": scale, "depth": depth, "plane": plane, "fiducial": fiducial,
          "selfcheck": selfcheck, "theory": theory, "extra": extra}
    return {"markdown": md, "json": js, "html": md_to_html(md, f"Absolute accuracy — {dataset_id}")}


def md_to_html(md: str, title: str) -> str:
    """Tiny Markdown→HTML (headings, tables, bold/italic/code, lists, quotes, images)."""
    def inline(s):
        s = html.escape(s)
        s = re.sub(r"\*\*(.+?)\*\*", r"<b>\1</b>", s)
        s = re.sub(r"(?<![\w*])_(.+?)_(?![\w*])", r"<i>\1</i>", s)
        s = re.sub(r"`(.+?)`", r"<code>\1</code>", s)
        s = re.sub(r"!\[(.*?)\]\((.*?)\)", r'<img alt="\1" src="\2" style="max-width:100%">', s)
        return s
    out, lines, i = [], md.split("\n"), 0
    while i < len(lines):
        ln = lines[i]
        if ln.startswith("|") and i + 1 < len(lines) and re.match(r"^\|[-| ]+\|$", lines[i + 1].strip()):
            hdr = [c.strip() for c in ln.strip().strip("|").split("|")]
            out.append("<table><tr>" + "".join(f"<th>{inline(c)}</th>" for c in hdr) + "</tr>")
            i += 2
            while i < len(lines) and lines[i].startswith("|"):
                out.append("<tr>" + "".join(f"<td>{inline(c.strip())}</td>" for c in lines[i].strip().strip("|").split("|")) + "</tr>")
                i += 1
            out.append("</table>")
            continue
        m = re.match(r"^(#+) (.*)", ln)
        if m:
            out.append(f"<h{len(m.group(1))}>{inline(m.group(2))}</h{len(m.group(1))}>")
        elif ln.startswith("- "):
            out.append(f"<ul><li>{inline(ln[2:])}</li></ul>")
        elif ln.startswith("> "):
            out.append(f"<blockquote>{inline(ln[2:])}</blockquote>")
        elif ln.strip():
            out.append(f"<p>{inline(ln)}</p>")
        i += 1
    css = ("body{font-family:sans-serif;max-width:1200px;margin:2em auto;padding:0 1em}table{border-collapse:collapse;margin:1em 0;font-size:90%}"
           "td,th{border:1px solid #bbb;padding:3px 8px}th{background:#eee}blockquote{border-left:4px solid #c33;margin:1em 0;padding:.3em 1em;background:#fee}code{background:#eee}")
    return f"<!doctype html><html><head><meta charset='utf-8'><title>{html.escape(title)}</title><style>{css}</style></head><body>{''.join(out)}</body></html>"


def write_report(rep: dict, out_dir, name: str = "absacc_report", formats=("md", "json", "html")) -> dict:
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    paths = {}
    if "md" in formats:
        paths["md"] = out / f"{name}.md"
        paths["md"].write_text(rep["markdown"])
    if "json" in formats:
        paths["json"] = out / f"{name}.json"
        paths["json"].write_text(json.dumps(rep["json"], indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o)))
    if "html" in formats:
        paths["html"] = out / f"{name}.html"
        paths["html"].write_text(rep["html"])
    return {k: str(v) for k, v in paths.items()}
