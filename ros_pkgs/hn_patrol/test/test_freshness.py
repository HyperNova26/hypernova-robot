# SPDX-License-Identifier: Apache-2.0
"""Check the age of motion inputs against a fixed baseline without reissuing a lease."""
import json
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace as Fields

import numpy as np
import pytest

import fastdds_audit
import freshness_audit
import freshness_baseline as baseline
import freshness_trial as trial
from hn_patrol.control import state_window
from test_fastdds_audit import MS, recording
from test_stand_evidence import save
from timing_trial import verify_timing


@pytest.mark.parametrize("source", range(3))
@pytest.mark.parametrize("age,valid", [
    (-1, False), (0, True), (100*MS-1, True), (100*MS, False), (119*MS, False), (120*MS, False),
])
def test_reserve_one_full_period_on_every_original_stamp(source, age, valid):
    now = 1000*MS+age
    stamps = [now//MS]*3
    stamps[source] = 1000
    assert state_window(stamps, now) is valid


@pytest.mark.parametrize("sources", [None, 3, (), (2, 2), (2, 2, 2, 2), (0, 2, 2), (True, 2, 2), (2., 2, 2)])
def test_missing_or_invalid_sources_fail_closed(sources):
    assert not state_window(sources, 5*MS)


def test_gate_only_vetoes_and_never_redates_an_expired_lease(monkeypatch):
    gate = trial.Freshness("latest")
    driver = Fields(motion=Fields(seq=21), decision_received_ns=1001*MS, source_times=lambda: (1000,)*3)
    moving, zero = (.45, 0., 0.), (0., 0., 0.)
    monkeypatch.setattr(trial, "time", Fields(monotonic_ns=lambda: 1099*MS))
    assert gate.before(driver, moving, 1100) == (moving, "")
    assert gate.before(driver, moving, 1099) == (zero, "MOTION_LEASE_EXPIRED")
    monkeypatch.setattr(trial, "time", Fields(monotonic_ns=lambda: 1100*MS))
    assert gate.before(driver, moving, 1150) == (zero, trial.WINDOW)
    assert gate.snapshot["window_request"] == moving
    assert gate.before(driver, zero, 0) == (zero, "")
    assert gate.observer(Fields) is Fields
    with pytest.raises(ValueError):
        trial.Freshness("invalid")


def test_preempt_once_between_sample_and_use_and_latch_at_exact_deadline(monkeypatch):
    from lease_trial import EXPIRED, LeaseTrial

    now = 1044*MS
    pauses = []

    def pause(seconds):
        nonlocal now
        pauses.append(seconds)
        now += round(seconds*10**9)

    monkeypatch.setattr(trial, "time", Fields(monotonic_ns=lambda: now, sleep=pause))
    gate, watch = trial.Freshness("edge"), LeaseTrial()
    driver = Fields(motion=Fields(seq=5), decision_received_ns=1002*MS, source_times=lambda: (1000,)*3)
    moving = (.45, 0., 0.)
    gate.after_step = 12
    assert gate.before(driver, moving, 1080) == (moving, "")
    now += MS
    assert not watch.check(moving, now/MS, 1000, 1080, 1, retired=False, active_generation=1, goal_id="W1")
    assert gate.before(driver, moving, 1080) == (trial.stop(), EXPIRED)
    assert gate.start_ns == 1045*MS and gate.snapshot["window_ns"] == 1080*MS
    watch.latch_at_use(gate.snapshot["window_ns"])
    assert not watch.may_move and watch.sample()["lease_latched"]
    assert watch.check(trial.stop(), now/MS, 1000, 1080, 1, retired=True, active_generation=0, goal_id=None) == EXPIRED
    gate.before(driver, moving, 1090)
    assert pauses == [.035]


def fresh_recording(root, index):
    path, r, a, mission, _ = recording(root, index)
    r["freshness"] = dict(mode="latest", profile=trial.PROFILE.copy(), after_step=None, start_ns=None, skipped=[],
                          observer_depth=1, receiver_depth=10)
    n = r["step_count"]
    times = a["lease_ms"][:, 0]
    a.update(window_ns=times*MS + 1, decision_seq=100+np.arange(n), window_request=a["turn_request"].copy(),
             decision_received_ns=(times-8)*MS)
    for d in r["robustness"]["decisions"]:
        k = int(np.searchsorted(times, d["issued_ms"]+20))
        d["seq"] = int(a["decision_seq"][k])
        a["source_ms"][k, 2] = d["issued_ms"]
    r["timing_check"] = verify_timing(r, a, mission)
    save(path, r, a, mission)
    return path, r, a, mission


def test_independent_m19_batch_and_previous_audits(tmp_path):
    paths = [fresh_recording(tmp_path, i)[0] for i in range(4)]
    report = freshness_audit.summarize(paths, "delay20")
    assert report["passed"] and report["repeat_passed"] and report["comparable"], report["runs"]
    assert all(not row["freshness"]["veto_steps"] for row in report["runs"])
    assert not fastdds_audit.summarize(paths, "delay20")["passed"]
    assert not freshness_audit.summarize(paths, "gap")["passed"]
    assert not freshness_audit.summarize([paths[0]]*2, "delay20")["passed"]


@pytest.mark.parametrize("change", ["depth", "receiver_depth", "profile", "late", "early", "seq", "receipt",
                                    "stamp", "window", "candidate", "gap", "missing", "clock", "future", "veto"])
def test_tamper_is_detected(tmp_path, change):
    path, r, a, _ = fresh_recording(tmp_path, 0)
    cfg = r["freshness"]
    if change == "depth":
        cfg["observer_depth"] = 10
    elif change == "receiver_depth":
        cfg["receiver_depth"] = 1
    elif change == "profile":
        cfg["profile"]["reserve_ms"] = 0
    elif change == "late":
        a["decision_received_ns"][1] = a["tick_ns"][1]+1
    elif change == "early":
        a["decision_received_ns"][1] = a["done_ns"][0]-1
    elif change == "seq":
        a["decision_seq"][3] = a["decision_seq"][2]
    elif change == "receipt":
        a["decision_received_ns"][2] = a["decision_received_ns"][1]
    elif change == "stamp":
        a["source_ms"][r["robustness"]["decisions"][0]["seq"]-100, 2] -= 1
    elif change == "window":
        a["window_ns"][1] = a["done_ns"][1]+1
    elif change == "candidate":
        a["window_request"][3, 0] = .6
    elif change == "gap":
        cfg["skipped"] = [[1, 2, 3]]
    elif change == "missing":
        del r["fastdds"]
    elif change == "clock":
        a["window_ns"][3] = int(a["lease_ms"][3, 0]*MS)-1
    elif change == "future":
        a["source_ms"][0, 0] = a["window_ns"][0]//MS + 1
    else:
        k = np.flatnonzero(a["policy_input"].any(axis=1))[0]
        a["source_ms"][k, 1] = a["window_ns"][k]//MS - 100
    with pytest.raises((ValueError, KeyError)):
        trial.verify_window(r, a)


def gap_case(patrol_age):
    n, k, h, j = 100, 47, 53, 60
    now = 1000+np.arange(n)*20
    seq = 10+np.arange(n)
    seq[k+1:j] = seq[k+1]
    source = np.tile(now[:, None]-5, (1, 3))
    source[k+1:j, 2] = source[k+1, 2]
    rx = source[:, 2]+1
    ready = now-source[:, 2] < 120
    cmd = np.zeros((n, 3))
    cmd[1:h, 0] = .25
    req = cmd.copy()
    req[h, 0] = .25
    z = np.zeros((n, 3))
    a = dict(window_ns=now*MS, source_ms=source, decision_received_ns=rx*MS, decision_seq=seq,
             lease_ms=np.column_stack((now, now-20, now+60)), lease_watched=np.arange(n) <= h,
             lease_generation=np.ones(n, int), lease_nav_generation=np.ones(n, int), generation=np.ones(n, int),
             lease_retired=np.arange(n)>h, lease_zero_grant=np.zeros(n, bool), authority_active=np.arange(n)<=h,
             done_ns=(now+16)*MS, tick_ns=(now-2)*MS, service_end_ns=(now+18)*MS, window_request=req,
             turn_request=cmd.copy(), command=cmd.copy(), policy_input=cmd.copy(), delivered=np.full(n, 6),
             velocity=z, omega=z, dq=np.zeros((n, 12)), nav_clock=.02*np.arange(n), walk_ready=ready,
             lease_latched=np.zeros(n, bool), joint_dwell=np.arange(n)>h+25, stopped=np.arange(n)>h+25)
    reason = trial.WINDOW if patrol_age < 120 else "STATE_STALE"
    events = ["acquire", "FollowPath", "revoke", "canceled"]
    cutoff = dict(reason=trial.WINDOW, revoked_ns=int(now[h])*MS+1, patrol_ms=int(source[h, 2])+patrol_age)
    f = dict(mode="gap", profile=trial.PROFILE, observer_depth=1, receiver_depth=10,
             after_step=k, start_ns=int(now[k]+18)*MS, cutoff=cutoff,
             skipped=[[int(now[k]+37+20*i)*MS, int(seq[k+1])+1+i, int(now[k]+20+20*i)] for i in range(11)])
    d = dict(seq=int(seq[h])+5, issued_ms=int(now[h]-20), expires_ms=int(now[h]+60),
             active=True, generation=1, retired=False, velocity=[.25, 0., 0.])
    packets = [dict(seq=int(seq[k]), issued_ms=int(source[k, 2]))]
    packets.extend(dict(seq=s, issued_ms=stamp) for _, s, stamp in f["skipped"])
    packets[5] = d
    r = dict(freshness=f, fastdds={}, step_count=n, held_step=h, measured_stop=True, nav_canceling=False,
             events=events, last_reason=reason, canceled=1, nav_actions=1,
             robustness=dict(name="combined13", delay_after_step=2, decisions=packets))
    nav = [dict(kind="NAV2", detail=dict(event=e, sim_time_s=a["nav_clock"][h-1], generation=1,
                                       identity=["W1", "job", 1])) for e in events]
    m = dict(run=dict(status="HELD", reason=reason, id="job", attempt=1), visits=[],
             events=nav+[dict(kind="GOAL", detail=dict(goal=dict(name="W1", id="W1", run_id="job", attempt=1))),
                         dict(kind="REVOKE", detail=dict(goal_id="W1", reason=reason)),
                         dict(kind="HELD", detail=dict(reason=reason))])
    return r, a, m


@pytest.mark.parametrize("age", [105, 119, 120, 121])
def test_prephysics_veto_and_later_patrol_priority_are_distinct(age):
    r, a, m = gap_case(age)
    check = trial.verify_gap(r, a, m)
    assert check["fault"] == trial.WINDOW and check["patrol_age_ms"] == age
    assert check["patrol_reason"] == ("STATE_STALE" if age >= 120 else trial.WINDOW)
    assert check["held_step"] == 53 and check["restored_step"] == 60


@pytest.mark.parametrize("bad", ["revoked", "age", "motion", "cancel", "short", "seq", "stale", "silent", "stamp",
                                 "late", "drift", "expired", "duplicate", "grant", "generation", "reason", "wake",
                                 "forged", "poll", "identity", "retired", "zero", "active", "watch", "unretired"])
def test_an_unrelated_hold_or_no_stop_cannot_pass_as_an_observer_gap(bad):
    r, a, m = gap_case(119)
    f, h = r["freshness"], r["held_step"]
    if bad == "revoked":
        f["cutoff"]["revoked_ns"] = int(a["window_ns"][h])-1
    elif bad == "age":
        f["cutoff"]["patrol_ms"] += 1
    elif bad == "motion":
        a["command"][h, 0] = .25
    elif bad == "cancel":
        m["events"][2]["detail"]["sim_time_s"] += .02
    elif bad == "short":
        f["skipped"] = f["skipped"][:4]
    elif bad == "seq":
        f["skipped"][3][1] += 1
    elif bad == "stale":
        a["walk_ready"][:] = True
    elif bad == "silent":
        a["walk_ready"][-1] = False
    elif bad == "stamp":
        f["start_ns"] = int(a["tick_ns"][h])
    elif bad == "late":
        a["window_ns"][h] += 15*MS
    elif bad == "drift":
        a["dq"][-8, 11] = .1
    elif bad == "expired":
        r["robustness"]["decisions"][5]["retired"] = True
    elif bad == "forged":
        for row in f["skipped"]:
            row[2] -= 100
    elif bad == "poll":
        f["skipped"][2][0] -= 3*MS
    elif bad == "identity":
        for e in m["events"][:4]:
            e["detail"]["identity"][1] = "other"
    elif bad == "retired":
        a["lease_retired"][h] = True
    elif bad == "zero":
        a["lease_zero_grant"][h] = True
    elif bad == "active":
        a["authority_active"][-1] = True
    elif bad == "watch":
        a["lease_watched"][-1] = True
    elif bad == "unretired":
        a["lease_retired"][-1] = False
    elif bad == "duplicate":
        m["events"].append(m["events"][-1])
    elif bad == "grant":
        a["window_request"][h, 0] = .5
    elif bad == "generation":
        a["generation"][-1] += 1
    elif bad == "reason":
        r["last_reason"] = "STATE_STALE"
    else:
        m["events"].append(dict(kind="REACTIVATED"))
    with pytest.raises(ValueError):
        trial.verify_gap(r, a, m)


@pytest.mark.parametrize("source", range(3))
def test_age_is_measured_at_input_and_only_nonzero_inputs_change(source):
    now = np.array([200., 399.999, 500., 599.999, 800.])
    source_ms = np.tile(np.array([200, 300, 400, 500, 800])[:, None], 3)
    source_ms[3, source] = 600  # Future.
    source_ms[4, source] = 670  # Already stopped.
    source_ms[2] = 480
    source_ms[2, source] = 400
    cmd = np.ones((5, 3))
    cmd[-1] = 0
    a = dict(lease_ms=np.column_stack([now, now-40, now+40]), source_ms=source_ms, policy_input=cmd)
    summary = baseline.compare(dict(held_step=None), a)
    assert summary["blocked_ticks"] == 3 and summary["changed_input_ticks"] == [2, 3]
    assert summary["blocked_by_source"][baseline.SOURCES[source]] == 3
    assert summary["moving_peak_age_ms"][baseline.SOURCES[source]] == 100
    assert cmd[2].all() and cmd[3].all()


def hold():
    # A delayed command subscriber still has 52 ms of original lease.
    # The separate patrol subscriber has an older observation.
    n, k = 7, 3
    r = dict(held_step=k, last_reason="STATE_STALE", mission=dict(status="HELD", reason="STATE_STALE"),
             phases=[dict(step=k, phase="HELD")], hold_observation_s=.06, drift_after_hold_m=.04,
             robustness=dict(decisions=[dict(seq=2237, issued_ms=529), dict(seq=2238, issued_ms=549)]))
    now = np.arange(n)*32+461
    a = dict(lease_ms=np.column_stack([now, now-28, now+52]), source_ms=np.tile(now[:, None]-5, 3),
             done_ns=(now+24)*baseline.MS, service_prior=np.array([3, 0, 0, 0, 0, 8, 3]),
             delivered=np.array([0, 0, 0, 1, 2, 2, 2]), policy_input=np.zeros((n, 3)),
             xyz=np.zeros((n, 3)), service_polls=np.full(n, 6))
    a["xyz"][k+1, 0] = .04
    a["policy_input"][k, 0] = .45
    a["source_ms"][:k+1, 2] = 449
    return r, a


def test_hold_preserves_the_input_prior_to_detection_and_distinct_receive_paths():
    r, a = hold()
    out = baseline.compare(r, a)
    h = out["hold"]
    assert out["changed_input_ticks"] == [3] and h["would_veto"]
    assert h["recorded_input"] == [.45, 0, 0] and not h["zero_from_hold"] and h["zero_from_next_step"]
    assert h["age_at_input_ms"]["motion"] == 108 and h["age_at_done_ms"]["motion"] == 132
    assert h["receiver"]["issue_minus_patrol_ms"] == 80 and h["receiver"]["last_delivered"]["seq"] == 2237
    assert h["receiver"]["expiry_ms"] - h["receiver"]["sample_ms"] == 52
    assert h["prior_unpolled_steps"] == 2 and h["unpolled_span"] == dict(first=1, last=4, ticks=4)
    assert h["max_displacement_m"] == .04 and h["observation_s"] == .06
    a["delivered"][3] = 0
    a["policy_input"][4, 0] = .3
    h = baseline.compare(r, a)["hold"]
    assert not h["zero_from_next_step"] and h["receiver"]["last_delivered"] is None


@pytest.mark.parametrize("fault", ["reason", "step", "duration", "drift"])
def test_hold_cannot_be_relabelled_or_shortened(fault):
    r, a = hold()
    if fault == "reason":
        r["last_reason"] = "MOTION_LEASE_EXPIRED"
    elif fault == "step":
        r["held_step"] += 1
    elif fault == "duration":
        r["hold_observation_s"] = 0.
    else:
        r["drift_after_hold_m"] = 0.
    with pytest.raises(ValueError, match="hold"):
        baseline.compare(r, a)


@pytest.mark.parametrize("fault", ["runtime", "resources", "source", "delivery", "report", "m19", "trace"])
def test_recheck_original_m18_files_before_comparing(tmp_path, fault):
    path, r, a, mission, data = recording(tmp_path, 0)
    if fault == "runtime":
        r["fastdds"]["publishers"]["/cmd_vel"]["owner"] = "other"
    elif fault == "resources":
        data["started_ns"] = int(a["tick_ns"][0])+1
        (path/"resources.json").write_text(json.dumps(data))
    elif fault == "source":
        a["source_ms"][7, 1] += 200
    elif fault == "delivery":
        r["robustness"]["decisions"][0]["delivery_ns"] += 1
    elif fault == "report":
        r["disturbance_check"] = {}
    elif fault == "m19":
        r["freshness"] = {}
    else:
        a["decision_received_ns"] = a["tick_ns"]
    save(path, r, a, mission)
    report = baseline.summarize([path])
    assert not report["complete"] and not report["passed"] and report["counts"] == {"invalid": 1}
    assert not report["unique_recordings"] and "baseline" not in report["runs"][0]


def test_cli_preserves_failures_and_duplicates(tmp_path):
    first = recording(tmp_path, 0)[0]
    second, r, a, mission, _ = recording(tmp_path, 1)
    r.update(passed=False, last_reason="STATE_STALE")
    save(second, r, a, mission)
    cmd = [sys.executable, "-B", str(Path(baseline.__file__)), str(first)]
    clean = json.loads(subprocess.check_output(cmd, text=True))
    assert clean["passed"] and clean["complete"] and not clean["closed_loop"] and not clean["physics_replayed"]
    assert not clean["hardware_approved"] and not clean["policy_approved"]
    result = subprocess.run([*cmd, str(second)], capture_output=True, text=True)
    report = json.loads(result.stdout)
    assert result.returncode == 1 and report["complete"] and not report["passed"]
    assert report["failed_recordings"] == 1 and report["runs"][1]["reason"] == "STATE_STALE"
    report = baseline.summarize([first, second, second, tmp_path/"missing"])
    assert not report["complete"] and report["unique_recordings"] == 2 and report["failed_recordings"] == 1
    assert report["counts"] == dict(succeeded=1, failed=1, duplicate=1, missing=1)
    assert not baseline.summarize([])["complete"]
