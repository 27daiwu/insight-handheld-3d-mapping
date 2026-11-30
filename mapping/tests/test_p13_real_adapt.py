"""P1.3 unit tests for the real-Insight-9 adaptation (no ROS bag needed)."""
import numpy as np

from insight_mapping import bagio
from insight_mapping.p13 import fuse, metrics


class _M:  # tiny stand-in for PoseStamped
    class header:
        class stamp:
            sec, nanosec = 5, 7
        frame_id = "world"

    class pose:
        class position:
            x, y, z = 1.0, 2.0, 3.0

        class orientation:
            x, y, z, w = 0.0, 0.0, 0.0, 2.0     # un-normalised on purpose


def test_pose_to_row_normalises_and_sets_child():
    st, par, ch, t, q, *_ = bagio.pose_to_row(_M, "imu")
    assert (st, par, ch) == (5_000_000_007, "world", "imu")
    assert np.allclose(t, [1, 2, 3]) and np.isclose(np.linalg.norm(q), 1.0)


def test_depth_sentinel_65535_is_invalid():
    d = np.array([[500, 65535], [0, 3000]], np.uint16)
    out = bagio.depth_to_mm_u16(d, "mono16")
    assert out[0, 1] == 0 and out[0, 0] == 500 and d[0, 1] == 65535     # input untouched


def test_vio_jump_removal_makes_track_continuous():
    n = 200
    t = np.arange(n) * 10_000_000
    p = np.zeros((n, 3)); p[:, 0] = np.arange(n) * 0.001            # 10 cm/s
    p[120:, 0] += 0.12                                               # 12 cm jump in one 10 ms step
    T = np.tile(np.eye(4), (n, 1, 1)); T[:, :3, 3] = p
    v = {"stamp_ns": t, "T": T}
    j = fuse.detect_vio_jumps(v)
    assert list(j) == [119]
    v2, info = fuse.remove_vio_jumps(v, j)
    step = np.linalg.norm(np.diff(v2["T"][:, :3, 3], axis=0), axis=1)
    assert step.max() < 0.002 and abs(info[0]["excess_norm_m"] - 0.12) < 0.002


def test_trajectory_agreement_is_zero_for_identical(tmp_path):
    from insight_mapping.slam import pipeline as sp
    ts = np.arange(50) * 33_000_000
    T = np.tile(np.eye(4), (50, 1, 1)); T[:, 0, 3] = np.linspace(0, 1, 50); T[:, 1, 3] = np.sin(np.linspace(0, 3, 50))
    p = tmp_path / "t.csv"; sp.trajectory_to_csv(p, ts, T)
    r = metrics.traj_agreement(p, p)
    assert r["rigid"]["rmse_m"] < 1e-9 and abs(r["path_length_ratio_b_over_a"] - 1) < 1e-9
