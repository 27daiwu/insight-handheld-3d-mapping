"""Evaluate the frozen P1.3 maps (map.ply = accumulated points, mesh.ply = 2 cm TSDF mesh) with the P1.4 geomq metrics."""
import json
from pathlib import Path
from insight_mapping.extract import Extracted
from insight_mapping.p14 import geomq
W14 = Path("work/p14"); out = {}
for s in ("wall_test", "scale_test", "room_loop"):
    ex = Extracted(W14 / s); tr = W14 / s / "runs/p13_vio_jumpfix/trajectory.csv"
    for f in ("map.ply", "mesh.ply"):
        m = geomq.evaluate_map(W14 / s / "runs/p13_vio_jumpfix" / f, (ex, tr))
        out[f"{s}/{f}"] = m
        print(s, f, json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in m["headline"].items()}), flush=True)
Path(W14 / "wall_test/depth_study/p13_reference_metrics.json").write_text(json.dumps(out, indent=1, default=float))
