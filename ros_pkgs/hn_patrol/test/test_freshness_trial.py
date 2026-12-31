# SPDX-License-Identifier: Apache-2.0
"""M19 boundary cases on the monotonic clock. No ROS or robot."""
from types import SimpleNamespace as Fields

import numpy as np
import pytest

import fastdds_audit
import freshness_audit
import freshness_trial as trial
from hn_patrol.control import state_window
from test_fastdds_audit import MS, recording
from test_settle_audit import save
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
