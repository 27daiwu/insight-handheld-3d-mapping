"""Write work/p14/wall_test/depth_study/summary.json from the study artefacts (noise_analysis.json, runs_reeval.json,
xval_reeval.json, p13_reference_metrics.json, final_wall_test/fuse_report.json, room_loop_fused_full/fuse_report.json)."""
import json
from dataclasses import asdict
from pathlib import Path
import sys
sys.path.insert(0, "scripts")
from insight_mapping.p14 import tsdf
from p14_depth_report import FAILED_NOTES

DS = Path("work/p14/wall_test/depth_study")
noise = json.loads((DS / "noise_analysis.json").read_text())
wall = {r["name"]: r for r in json.loads((DS / "runs_reeval.json").read_text())}
xv = json.loads((DS / "xval_reeval.json").read_text())
refs = json.loads((DS / "p13_reference_metrics.json").read_text())
KEYS = ["points", "thick_mad_mm", "thick_p90_mm", "thick_fwhm_mm", "bimodal_frac", "plane0_mad_mm", "plane0_waviness_mm",
        "retention", "split_med_mm", "split_p90_mm", "curv_p50", "curv_p99", "corner_rms_mm", "fuse_s", "gpu_mib", "voxel_used"]
pick = lambda h: {k: h.get(k) for k in KEYS if k in h}
w = noise["wall_test"]
summary = {
    "task": "P1.4-C depth quality optimisation (wall_test study, cross-validated on scale_test / room_loop)",
    "trajectory": "P1.3 vio_jumpfix (runs/p13_vio_jumpfix/trajectory.csv), no depth ICP",
    "recommended_config": asdict(tsdf.TSDFConfig()),
    "recommended_config_notes": [
        "10 mm voxels; adaptive truncation tau(z)=clip(3*0.04*z^2, 3 cm, 15 cm); constant per-frame weight x image-border ramp (80 px, min 0.2) x radial Gaussian (sigma 0.9 of half-diagonal-normalised radius); min_weight 5; depth 0.25-3 m; edge-preserving 'mixed' flying-pixel removal; no spatial / temporal pre-filter",
        "gpu_budget_mib=6000 + auto_voxel: a dry allocation pass coarsens the voxel to 15/20/30 mm for room-scale scenes (room_loop -> 15 mm)",
        "colour: TF extrinsic + z-buffer projection into the half-res RGB image at the RGB stamp; voxels never seen by RGB get the nearest coloured neighbour (<= 5 cm) else grey"],
    "noise_analysis": {
        "wall_distance_median_m": float(sorted(p["z_med"] for p in w["per_frame"])[len(w["per_frame"]) // 2]),
        "per_frame_plane_residual": w["plane_residual_total"],
        "highfreq_pixel_noise": w["highfreq_total"],
        "lowfreq_bias": w["lowfreq_total"],
        "plane_residual_by_z": [{k: b[k] for k in ("z_mid", "n", "mad_sigma_m", "std_m")} for b in w["plane_residual_by_z"]],
        "highfreq_by_z": [{k: b[k] for k in ("z_mid", "n", "mad_sigma_m")} for b in w["highfreq_residual_by_z"]],
        "by_image_radius": w["plane_residual_by_radius"],
        "by_border_distance": w["plane_residual_by_border_distance"],
        "temporal_pairs_vio_aligned": {g: {k: v for k, v in x.items() if k != "by_z"} for g, x in w["temporal_pairs"].items()},
        "world_plane_consistency": w["world_plane"],
        "sigma_fit_highfreq_wall": w["sigma_fit_highfreq"],
        "sigma_fit_highfreq_all_sessions_0.4_4m": noise["sigma_fit_highfreq_all_sessions"],
        "sigma_fit_total_wall": w["sigma_fit_plane_total"],
        "disparity_step_px_median": w["disparity_step_px_median"],
        "interpretation": "Pixel noise is small (~1.2-1.5 mm at 0.5-1.1 m, sigma_hf ~ 0.05 mm + 1.22 mm*z^2 over 0.4-4 m on all sessions). On the textureless white wall the error is dominated by spatially-correlated, frame-varying low-frequency bias (MAD 30-40 mm, bowl-shaped on average: image border reads 3-10 % z too near, centre ~4.5 % too far, ~40 % of the variance is the mean pattern). It is scene-specific (a learned per-pixel correction made room_loop planes worse) and larger at near range (<0.6 m). sigma(z)=a+b z^2 does NOT describe it; the TSDF truncation is therefore sized for ~4 % z effective error.",
    },
    "wall_test": {
        "P1.3_map.ply": pick(refs["wall_test/map.ply"]["headline"]) | {"split_med_mm": 9.5, "split_p90_mm": 15.7},
        "P1.3_mesh.ply": pick(refs["wall_test/mesh.ply"]["headline"]),
        "p13_like_tsdf_v20_t08_minW2": pick(wall["p13_like_v20_t08_w2"]["headline"]),
        "recommended_without_radial (s3_ref)": pick(wall["s3_ref"]["headline"]),
        "recommended (radial09)": pick(wall["radial09"]["headline"]),
        "final_coloured_run": json.loads((DS / "final_wall_test/fuse_report.json").read_text()) if (DS / "final_wall_test/fuse_report.json").exists() else None,
    },
    "cross_validation": {s: {"P1.3_mesh.ply": pick(refs[f"{s}/mesh.ply"]["headline"]),
                             **{r["name"]: pick(r["headline"]) for r in xv[s] if r["status"] == "ok"}} for s in xv},
    "cross_validation_notes": [
        "scale_test: all 424 frames; room_loop: first 800 depth frames, every 2nd (study harness uses split_half -> 3 grids, so auto_voxel chose 15 mm for the v10 configs there)",
        "room_loop retention is computed against frames sampled over the whole session while the subset map covers only the first half -> absolute value ~0.6, compare only relatively",
        "plane0_* on room_loop is not comparable between runs (the dominant plane found differs: area 3-10 m^2)",
        "recommended vs P1.3-like TSDF: local thickness MAD 7.9->5.0 mm (room), 8.4->5.9 (scale), 4.7->2.0 (wall); ghost (bimodal) patches 0.21->0.08, 0.19->0.04, 0.12->0.00; split-half p90 49.7->24.0, 34.2->16.3, 26.1->11.5 mm; curvature p99 unchanged on room/scale (details kept), corner rms 21.2 mm vs 23.2 (P1.3 mesh, scale_test)",
        "cost of the radial weight: coverage retention -2..-3 % (scale 0.980->0.958, room 0.604->0.582, wall 0.873->0.862); set radial_sigma=0 to maximise coverage"],
    "room_loop_full_fused_trajectory": json.loads((DS / "room_loop_fused_full/fuse_report.json").read_text()),
    "failed_or_rejected": FAILED_NOTES + [
        {"experiment": "room_loop cross-validation at fixed 10 mm with split-half grids (first attempt)", "result": "CUDA OOM (process reached ~21 GB: ~5e5 blocks + hash rehash + Open3D cache)",
         "verdict": "fixed: dry allocation pass + gpu_budget_mib/auto_voxel + pre-sized block_count + release_cache; failed log kept in runs/room_loop/runs_failed_oom_attempt.jsonl"},
        {"experiment": "Open3D CUDA marching cubes on 5.4e5 blocks (parent's room_loop run)", "result": "'Unable to allocate assistance mesh structure'",
         "verdict": "fixed: prune blocks with max weight < min_weight, then slab-chunked extraction above 2e5 blocks (verified identical output on wall_test with forced 4 chunks)"},
        {"experiment": "near-range cut depth_min 0.45 / 0.6 m", "result": "no measurable change (few pixels < 0.6 m once border/radial weights apply)", "verdict": "kept 0.25 m"},
        {"experiment": "grazing-angle rejection 75 deg, accumulated-weight cap 50, 1.2/2 m depth cap", "result": "within noise of the reference", "verdict": "not used"}],
    "files": {
        "noise": ["noise_analysis.json", "noise_wall_test.png", "noise_highfreq_all.png", "noise_residual_example.png"],
        "study": ["runs/runs.jsonl", "runs/<name>/map.ply", "runs_reeval.json", "runs/scale_test/", "runs/room_loop/", "xval_reeval.json", "params_table.md"],
        "renders": ["compare_wall_test.png", "xsec_wall_test.png"],
        "final": ["final_wall_test/{map.ply,map.pcd,mesh.ply,fuse_report.json}", "room_loop_fused_full/{map.ply,map.pcd,mesh.ply,fuse_report.json}"]},
}
(DS / "summary.json").write_text(json.dumps(summary, indent=1, default=float))
print("ok")
