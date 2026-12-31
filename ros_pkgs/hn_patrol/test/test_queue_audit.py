# SPDX-License-Identifier: Apache-2.0
"""M20. Correlate independent charging, position, permit and mission clocks."""
import numpy as np
import pytest

from queue_audit import summarize, verify_energy, verify_ownership


def battery(stall):
    n, boundary = 370, 20
    last = 275 if stall else 24
    release = last+10
    t = np.arange(n)
    stamp = t/50
    xyz = np.zeros((n, 3))
    xyz[:6, 0] = np.linspace(12.5, 0, 6)
    current = (t >= boundary+3) & (t <= last)
    exits = [8, 14] if stall else [8, 14, 100, 200]
    cost = .002 * np.linalg.norm(np.diff(xyz, axis=0, prepend=xyz[:1]), axis=1)
    cost[exits] += .002
    pack = .145 + np.cumsum((0 if stall else .01)*current-cost)
    published = pack.copy()
    published[exits] += .002
    observed = published.astype(np.float32).astype(float)
    decision = np.r_[observed[0], observed[:-1]]
    phases = [dict(step=i-j, phase="INSPECT" if j else "PREPARE") for i in exits for j in (1, 0)]
    r = dict(step_count=n, phases=phases, held_step=last if stall else None, station=[0., 0.],
             queue=dict(case="stall" if stall else "complete"), trajectory_m=12.5,
             forecast_per_planned_m=.002, consumption_per_measured_m=.002)
    a = dict(observed_at=stamp, pack_soc=pack, soc=observed, decision_soc=decision, charging=current,
             docked=(t >= boundary+2) & (t < release), xyz=xyz, policy_input=np.zeros((n, 3)),
             window_request=np.zeros((n, 3)), charge_item=3*((t >= boundary) & ((t < release) | stall)))
    c = dict(initial_soc=decision[boundary], final_soc=decision[release], required_soc=.125,
             item_id=3, created_at=stamp[boundary], docked_at=stamp[boundary+2],
             started_at=stamp[boundary+3], ended_at=stamp[last+1], separated_at=stamp[release])
    return r, a, c, boundary


@pytest.mark.parametrize("stall", [True, False])
@pytest.mark.parametrize("defect", ["gain", "missing", "future", "stuck", "current", "dock", "out_of_station",
                                    "command", "early", "threshold", "meter", "clock", "foreign", "handoff"])
def test_cannot_pass_with_unmatched_charge_proof(stall, defect):
    r, a, c, k = battery(stall)
    verify_energy(r, a, c, k)
    if defect == "gain":
        a["pack_soc"][k+5:] += .01
    elif defect == "missing":
        r["phases"].pop()
    elif defect == "future":
        c["started_at"] += .02
    elif defect == "stuck":
        a["docked"][-1] = True
    elif defect == "current":
        a["charging"][k+3] = False
    elif defect == "dock":
        a["docked"][k+3] = False
    elif defect == "out_of_station":
        a["xyz"][:, 1] += .3
    elif defect == "command":
        a["window_request"][k+3, 0] = .1
    elif defect == "early":
        c["separated_at"] -= .02
    elif defect == "threshold":
        c["required_soc"] = .11
    elif defect == "meter":
        r["consumption_per_measured_m"] = .001
    elif defect == "clock":
        a["observed_at"][k] = a["observed_at"][k-1]
    elif defect == "foreign":
        a["soc"][k+1] = a["decision_soc"][k+2] = .99
    else:
        a["decision_soc"][k] += .001
    with pytest.raises(ValueError):
        verify_energy(r, a, c, k)


@pytest.mark.parametrize("defect", ["owner", "idle", "pose", "item", "soc", "phase"])
def test_two_jobs_cannot_share_authority_or_lose_position_history(defect):
    r = dict(step_count=20, phases=[dict(step=i, phase=phase, goal="W1")
                                     for i, phase in ((0, "NAV"), (3, "VERIFY"), (13, "NAV"), (16, "VERIFY"))])
    a = dict(policy_input=np.zeros((20, 3)), lease_generation=np.zeros(20, int),
             item=np.array([1]*8+[0]+[2]*10+[0]), decision_soc=np.full(20, .145),
             xyz=np.zeros((20, 3)), nav_observed_xy=np.zeros((20, 2)))
    a["policy_input"][[3, 16], 0] = .25
    a["lease_generation"][[3, 16]] = (1, 2)
    reports = [dict(run=dict(item_id=i, initial_soc=.145, final_soc=.145, status="SUCCEEDED"),
                    events=[dict(kind="NAV2", detail=dict(event="acquire", name="W1", generation=i))])
               for i in (1, 2)]
    verify_ownership(r, a, reports, 9)
    if defect == "owner":
        a["lease_generation"][16] = 1
    elif defect == "idle":
        a["policy_input"][8, 0] = .15
    elif defect == "pose":
        a["nav_observed_xy"][7, 1] += .1
    elif defect == "item":
        a["item"][12] = 1
    elif defect == "soc":
        a["decision_soc"][8] -= .01
    else:
        r["phases"][1]["phase"] = "IDLE"
    with pytest.raises(ValueError):
        verify_ownership(r, a, reports, 9)


def test_batch_never_discards_broken_attempts(tmp_path):
    paths = [tmp_path/"missing", tmp_path/"incomplete"]
    paths[1].mkdir()
    (paths[1]/"result.json").write_text("{}")
    for inputs in ([], paths):
        report = summarize(inputs)
        assert not report["passed"] and not report["repeat_passed"]
        assert [row["directory"] for row in report["runs"]] == list(map(str, inputs))
