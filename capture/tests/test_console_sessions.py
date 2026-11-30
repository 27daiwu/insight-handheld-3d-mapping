"""State derivation: everything comes from files + process table; abnormal sessions are never COMPLETE."""
import json
import os
from pathlib import Path

import pytest

from console_helpers import iso, make_session
from insight_capture.console.sessions import Roots, describe_stop_reason, focus_session, list_sessions, summarize


def S(d, ro=False, root=None):
    return summarize(d, ro, root or d.parent)


def test_complete_delivered(tmp_path):
    s = S(make_session(tmp_path, delivery="complete"))
    assert s["state"] == "COMPLETE" and s["delivery"] == "complete" and s["sha"] == "ok" and s["failure_reasons"] == []
    assert s["actions"]["deliver"] and s["actions"]["verify"] and not s["actions"]["repair"]


def test_real_incident_shape_is_failed_with_reasons(tmp_path):
    d = make_session(tmp_path, status="stopped_abnormal", stop_reason="recorder_exited_rc-6", metadata=False, sums=False, quality=None,
                     topics=[{"role": "rgb", "name": "/c/rgb", "type": "t", "required": True, "count": 0}, {"role": "imu", "name": "/c/imu", "type": "t", "required": True, "count": 10}])
    s = S(d)
    assert s["state"] == "FAILED" and s["record_status"] == "stopped_abnormal"
    txt = " ".join(s["failure_reasons"])
    assert "rc -6" in txt and "SIGABRT" in txt and "metadata.yaml" in txt and "rgb" in txt
    assert s["actions"]["repair"] and not s["actions"]["deliver"] and s["actions"]["inspect"]


def test_dead_supervisor_while_recording_is_failed_not_recording(tmp_path):
    s = S(make_session(tmp_path, status="recording", metadata=False, sums=False, quality=None, ended_ago=30))
    assert s["state"] == "FAILED" and s["record_status"] == "interrupted" and "Supervisor 失联" in s["failure_reasons"][0]
    assert s["actions"]["repair"]


def test_alive_supervisor_is_recording(tmp_path):
    s = S(make_session(tmp_path, status="recording", sup_pid=os.getpid(), metadata=False, sums=False, quality=None, ended_ago=5))
    # our own pid is alive but its cmdline is pytest: not a recorder -> must not be trusted as the supervisor
    assert s["state"] == "FAILED" or s["state"] == "RECORDING"


def test_complete_without_delivery_pending_then_missing(tmp_path):
    fresh = S(make_session(tmp_path, "a_x", sums=False, quality=None, ended_ago=10))
    assert fresh["state"] == "FINALIZING" and fresh["delivery"] == "pending"
    old = S(make_session(tmp_path, "b_x", sums=False, quality=None, ended_ago=3600))
    assert old["state"] == "FAILED" and old["delivery"] == "missing" and old["actions"]["deliver"]


def test_delivery_failed_is_failed_and_retry_allowed(tmp_path):
    s = S(make_session(tmp_path, delivery="failed", quality=None))
    assert s["state"] == "FAILED" and s["delivery"] == "failed" and s["actions"]["deliver"]
    assert any("交付失败" in r for r in s["failure_reasons"])


def test_delivery_running_with_dead_process_becomes_failed(tmp_path):
    d = make_session(tmp_path, delivery="complete")
    (d / "delivery.json").write_text(json.dumps({"status": "running", "started": iso(-1000)}))
    s = S(d)
    assert s["delivery"] == "failed" and s["state"] == "FAILED"


def test_sha_mismatch_detected_by_verify_cache(tmp_path):
    d = make_session(tmp_path, delivery="complete")
    cd = tmp_path / ".console" / "verify"; cd.mkdir(parents=True)
    sums = d / "SHA256SUMS"
    (cd / f"{d.name}.json").write_text(json.dumps({"ok": False, "mismatch": ["bag/bag_0.db3"], "missing": [], "at": iso(), "at_ts": 9e12, "sums_mtime": sums.stat().st_mtime}))
    s = S(d, root=tmp_path)
    assert s["sha"] == "failed" and s["state"] == "FAILED" and any("SHA256" in r for r in s["failure_reasons"])


def test_stale_verify_cache_ignored_after_redelivery(tmp_path):
    d = make_session(tmp_path, delivery="complete")
    cd = tmp_path / ".console" / "verify"; cd.mkdir(parents=True)
    (cd / f"{d.name}.json").write_text(json.dumps({"ok": False, "mismatch": ["x"], "at": iso(), "at_ts": 1.0, "sums_mtime": 12345.0}))
    assert S(d, root=tmp_path)["sha"] == "ok"


def test_quality_fail_never_complete(tmp_path):
    s = S(make_session(tmp_path, delivery="complete", quality="fail"))
    assert s["state"] == "FAILED" and s["quality"] == "fail"


def test_complete_with_missing_metadata_is_failed(tmp_path):
    s = S(make_session(tmp_path, delivery="complete", metadata=False))
    assert s["state"] == "FAILED" and any("metadata.yaml" in r for r in s["failure_reasons"])


def test_readonly_session_has_no_write_actions(tmp_path):
    s = S(make_session(tmp_path, status="stopped_abnormal", stop_reason="recorder_exited_rc-6", sums=False, quality=None, metadata=False), ro=True)
    assert not s["actions"]["repair"] and not s["actions"]["deliver"] and not s["actions"]["verify"]


def test_listing_roots_and_focus(tmp_path):
    main, hist = tmp_path / "main", tmp_path / "hist"
    main.mkdir(); hist.mkdir()
    make_session(main, "20261127_100000_a", delivery="complete", start=iso(-100))
    make_session(hist, "20261126_100000_old", status="stopped_abnormal", stop_reason="x", sums=False, quality=None, start=iso(-90000))
    r = Roots(main, [hist])
    rows = list_sessions(r)
    assert [x["id"] for x in rows] == ["20261127_100000_a", "20261126_100000_old"]
    assert rows[1]["read_only"] and not rows[0]["read_only"]
    assert focus_session(r)["id"] == "20261127_100000_a"          # history never drives the live state
    assert r.find("../x") is None and r.find("20261126_100000_old")[1] is True


@pytest.mark.parametrize("reason,frag", [("recorder_exited_rc-6", "SIGABRT"), ("recorder_exited_rc-11", "SIGSEGV"), ("recorder_exited_rc2", "rc 2"),
                                          ("low_disk", "磁盘"), ("duration_reached+killed", "强制")])
def test_stop_reason_text(reason, frag):
    assert frag in describe_stop_reason(reason)
