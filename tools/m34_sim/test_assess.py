# SPDX-License-Identifier: Apache-2.0
"""Negative controls for the cumulative acceptance report."""
import pytest

from assess import CLOSED, INTERFACE, OPERATOR_CHECKS, bench_gate, matrix, ops_gate
from m34_trace import check_case


def baseline():
    features = {}
    for i in range(1, 21):
        key = f"F{i:02}"
        status = "PARTIAL" if key in CLOSED or i == 16 else "FAIL" if i == 15 else "PASS"
        features[key] = dict(SIM=dict(status=status, failure="contact" if i == 15 else "", evidence=[]),
                             MOCK=dict(status="PARTIAL"), REAL="NOT_RUN")
    return dict(features=features, evidence={"m6": {"blockers": [
        "JOINT_LIMIT_VIOLATION", "STABLE_STOP_UNCONFIRMED", "NO_PHYSICAL_EVIDENCE"]}})


@pytest.mark.parametrize("change", ["real", "failed", "policy", "missing"])
def test_reject_false_approval(change):
    data = baseline()
    assert matrix(data)["verdict"] == "FAILED"
    assert matrix(data)["features"]["F16"]["SIM"]["status"] == "PARTIAL"
    if change == "real":
        data["features"]["F02"]["REAL"] = "PASS"
    elif change == "failed":
        data["features"]["F15"]["SIM"]["status"] = "PASS"
    elif change == "policy":
        data["evidence"]["m6"]["blockers"].pop()
    else:
        del data["features"]["F20"]
    with pytest.raises(ValueError):
        matrix(data)


@pytest.mark.parametrize("change", ["receipt", "stale", "grant", "support", "goal"])
def test_no_recovered_authority(change):
    sim = dict(simulation_only=True, hardware_approved=False, case="crc", run_ids=["abc"])
    row = dict(reason="RESTART", stale_denied=True, active_goals=0, drive_enabled=False)
    restart = dict(sim, restarts=[row, row.copy()])
    audit = dict(sim, robots=1, board="R7", policy_approved=False, outcome="HELD", fault="MOTOR_CRC",
                 observer=dict(state="UNSAFE"), metrics=dict(trunk_contact=True, supported_stop=False),
                 wire=dict(go_brake=12))
    reports = [dict(run=dict(id="abc", status="HELD", reason="MOTOR_CRC"))]
    check_case("crc", audit, restart, reports)
    if change == "receipt":
        restart["run_ids"] = ["other"]
    elif change == "stale":
        row["stale_denied"] = False
    elif change == "grant":
        row["drive_enabled"] = True
    elif change == "support":
        audit["observer"]["state"] = "SUPPORTED"
    else:
        row["active_goals"] = 1
    with pytest.raises(ValueError):
        check_case("crc", audit, restart, reports)


@pytest.mark.parametrize("change", ["tx_frames", "interface", "leg", "bus"])
def test_no_output_or_mixed_bench(change):
    cases = [dict(board=b, leg=l, expiry=True, restart=True, mcu_reboot=True, dma=True, bus_off=True)
             for b in ("PCBA", "R7") for l in ("FL", "FR", "RL", "RR")]
    rec = dict(board="R7", matched_axes=12, go_replies=12, if12_frames=5, reports=1,
               tx_frames=0, source_sha256="hash", replay_matched=True)
    bench = dict(simulation_only=True, hardware_approved=False, passed=True, output_symbols_absent=True,
                 replay_matched=True, arm_compile=True, interface=INTERFACE, tx_frames=0, recorded=rec,
                 rejected_configs=34, captures=94, cases=cases)
    bench_gate(bench, "hash", 1)
    if change == "leg":
        cases[0]["leg"] = "RR"
    elif change == "bus":
        rec["source_sha256"] = "wrong"
    else:
        bench[change] = 1
    with pytest.raises(ValueError):
        bench_gate(bench, "hash", 1)


def test_revoke_must_stop_patrol():
    checks = dict.fromkeys(OPERATOR_CHECKS, True)
    ops = dict(simulation_only=True, hardware_approved=False, passed=True, mode="MOCK", robot_count=1,
               external_access=False, checks=checks, tls=dict(mutual=True, version="TLSv1.3", listener="127.0.0.1"))
    ops_gate(ops)
    checks["revoke_stops_patrol"] = False
    with pytest.raises(ValueError):
        ops_gate(ops)


@pytest.mark.parametrize("change", ["command", "drift", "valid", "reason"])
def test_last_pose_cannot_authorize_motion(change, monkeypatch):
    from pathlib import Path
    packages = Path(__file__).resolve().parents[2]/"ros_pkgs"
    for folder in ("hn_patrol", "hn_patrol/test", "hn_gateway/test"):
        monkeypatch.syspath_prepend(str(packages/folder))
    from m34_checks import scan_pose

    point = [-48., 119.]
    row = dict(m1_pose=dict(validity=2, xy=point), applied=[0., 0., 0.],
               sensors=dict(reason="SCAN_STALE", latched=True))
    frozen = scan_pose(row, [dict(estimated=point)], None)
    recent = [dict(estimated=[-47., 119.])]
    assert scan_pose(row, recent, frozen) == point
    if change == "command":
        row["applied"][0] = .1
    elif change == "drift":
        row["m1_pose"]["xy"] = recent[0]["estimated"]
    elif change == "valid":
        row["m1_pose"]["validity"] = 1
    else:
        row["sensors"]["reason"] = "READY"
    with pytest.raises(ValueError):
        scan_pose(row, recent, frozen)
