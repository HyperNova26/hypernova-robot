# SPDX-License-Identifier: Apache-2.0
"""Passive joint catch mechanics, energy accounting and matched control trials."""
from copy import deepcopy
from dataclasses import asdict
from types import SimpleNamespace

import numpy as np
import pytest

from m23_world import STEP
from m271_support import Catch, CatchWorld, StopWorld, audit_catch


@pytest.mark.parametrize("invalid", [
    dict(delay_us=True), dict(delay_us=-1), dict(delay_us=.5),
    dict(axes=True), dict(axes=-1), dict(axes=0x1000),
    dict(stiffness=0), dict(stiffness=np.inf), dict(damping=-1),
    dict(gap=np.nan), dict(gap=-.1), dict(cap=0), dict(cap=True),
])
def test_invalid_mechanical_configuration(invalid):
    with pytest.raises(ValueError):
        Catch(**invalid)


@pytest.mark.parametrize("detected,delay,expected", [
    (STEP, 0, STEP), (STEP+1, 0, 2*STEP), (2*STEP-1, 1, 2*STEP),
    (2*STEP-1, 2, 3*STEP), (320, 10000, 11250),
])
def test_engagement_never_shortens_the_delay(detected, delay, expected):
    assert Catch(delay_us=delay).engage_at(detected) == expected


@pytest.mark.parametrize("detected", [True, -1, 0.5, np.nan])
def test_invalid_detection_clock(detected):
    with pytest.raises(ValueError):
        Catch().engage_at(detected)


def test_elastic_limit_precedes_combined_limit_and_masks_are_per_axis():
    delta = np.array([0., .125, -.125, .25, -.25, .375, -.375, .625, -.625, .125, -.125, .5])
    rate = np.array([0., 0., 0., 0., 0., 0., 0., -.75, .75, 3., -3., -1.])
    before = delta.copy(), rate.copy()
    # At slots 7 and 8 the damper opposes an already saturated spring.
    expected = np.array([0., 0., 0., -.5, .5, -1., 1., -.625, .625, -1., 1., -.5])
    for mask in (0, 0xfff, 0x800, 0xaaa):
        catch = Catch(stiffness=4., damping=.5, gap=.125, cap=1., axes=mask)
        result = catch.torque(delta, rate)
        assert np.array_equal(result, [x if mask & (1 << i) else 0. for i, x in enumerate(expected)])
    assert np.array_equal(delta, before[0]) and np.array_equal(rate, before[1])


@pytest.mark.parametrize("field", [0, 1])
@pytest.mark.parametrize("bad", [np.zeros(1), np.zeros(11), np.zeros((12, 1)), np.full(12, np.nan), np.full(12, np.inf)])
def test_no_broadcast_or_nonfinite_measurements(field, bad):
    inputs = [np.zeros(12), np.zeros(12)]
    inputs[field] = bad
    with pytest.raises(ValueError):
        Catch().torque(*inputs)


@pytest.fixture
def recorded():
    # Independent hand calculation at 800 Hz. Axis 11 moves from a nonzero
    # angle through the gap and the spring's linear and saturated regions.
    # Axis 0 also moves but its catch is disabled.
    catch = Catch(axes=0x800, stiffness=16., damping=.03125, gap=.00125, cap=.08, delay_us=STEP-1)
    detected = 3*STEP+1
    us = np.arange(3, 10)*STEP
    q, dq = np.zeros((2, len(us), 12))
    q[:, 11] = .125 + np.array([-.01, 0., .00125, .0025, .005, .0075, .0075])
    dq[:, 11] = [8., 1., 1., 2., 2., 0., 0.]
    q[:, 0], dq[:, 0] = -q[:, 11], -dq[:, 11]
    tau = np.zeros((5, 12))
    tau[:, 11] = [-.03125, -.03125, -.08, -.08, -.08]
    return dict(us=us, q=q, dq=dq, catch_us=us[2:].copy(), catch_nm=tau), detected, catch


def test_audit_uses_pre_step_state_and_independent_energy_accounting(recorded, monkeypatch):
    def forbidden(*args):
        pytest.fail("audit reused simulated reaction")

    monkeypatch.setattr(Catch, "torque", forbidden)
    measured = audit_catch(*recorded)
    assert measured == pytest.approx(dict(engaged_us=4*STEP, delay_us=STEP-1, peak_nm=.08,
                                         saturated_steps=3, max_stored_j=.0003,
                                         net_work_j=-.000478125, max_balance_j=-.0000390625))


@pytest.mark.parametrize("damage", [
    "start", "late", "missing", "duplicate", "joint_gap", "nonfinite", "disabled_torque",
    "clipped", "velocity", "wrong_axis_count", "q_broadcast", "dq_broadcast", "nonfinite_end",
])
def test_reject_inconsistent_reaction_trace(recorded, damage):
    trace, detected, catch = recorded
    if damage == "start":
        detected += 1
    elif damage == "late":
        trace["catch_us"][0] += 1
    elif damage == "missing":
        trace["catch_us"] = trace["catch_us"][1:]
        trace["catch_nm"] = trace["catch_nm"][1:]
    elif damage == "duplicate":
        trace["us"][4] = trace["catch_us"][2] = trace["us"][3]
    elif damage == "joint_gap":
        # Remove the same stationary grid point from the physics and catch logs.
        for name in ("us", "q", "dq"):
            trace[name] = np.delete(trace[name], 5, axis=0)
        for name in ("catch_us", "catch_nm"):
            trace[name] = np.delete(trace[name], 3, axis=0)
    elif damage == "nonfinite":
        trace["catch_nm"][0, 11] = np.nan
    elif damage == "disabled_torque":
        trace["catch_nm"][0, 0] = .001
    elif damage == "clipped":
        trace["catch_nm"][3, 11] = -.09
    elif damage == "velocity":
        trace["dq"][1, 11] = -1.
    elif damage == "wrong_axis_count":
        trace["catch_nm"] = trace["catch_nm"][:, :-1]
    elif damage == "q_broadcast":
        trace["q"] = trace["q"][:, -1:]
    elif damage == "dq_broadcast":
        trace["dq"] = trace["dq"][:, -1:]
    else:
        trace["dq"][-1, 0] = np.nan
    with pytest.raises(ValueError):
        audit_catch(trace, detected, catch)


def test_late_dissipation_cannot_erase_prior_energy_injection():
    # All three torques agree with the constitutive law. A forged first
    # displacement stores energy from rest before a larger subsequent loss.
    us = np.arange(1, 5)*STEP
    q, dq = np.zeros((2, 4, 12))
    q[:, 0] = [0., .002, .006, .006]
    dq[1, 0] = 3.2
    tau = np.zeros((3, 12))
    tau[:, 0] = [0., -1., -.006]
    trace = dict(us=us, q=q, dq=dq, catch_us=us[1:], catch_nm=tau)
    with pytest.raises(ValueError, match="energy"):
        audit_catch(trace, STEP, Catch(delay_us=0, gap=0, stiffness=1, damping=1, cap=1))


@pytest.fixture
def world(monkeypatch):
    # No solver or actuator. Inspect precisely which force slots the wrapper
    # exposes to its parent before and after each integration boundary.
    def init(w):
        w.q = np.arange(7, 19)
        w.v = np.arange(6, 18)[::-1]
        w.now = STEP
        w.expires = {}
        w.data = SimpleNamespace(qpos=np.zeros(19), qvel=np.zeros(18), ctrl=np.arange(12.),
                                 qfrc_applied=np.zeros(18), xfrc_applied=np.zeros((2, 6)))
        w.seen = []

    def advance(w, end):
        assert end >= w.now
        w.seen.append((end, w.data.qfrc_applied.copy()))
        w.data.qpos[w.q] += .02
        w.data.qvel[w.v] = 1.
        w.now = end
        w.expires = {slot: t for slot, t in w.expires.items() if t > end}

    monkeypatch.setattr(StopWorld, "__init__", init)
    monkeypatch.setattr(StopWorld, "advance", advance)
    return CatchWorld(catch=Catch(delay_us=0, axes=1))


def test_catch_anchors_once_and_only_loads_selected_joint(world):
    with pytest.raises(ValueError):
        world.trip(STEP-1)
    world.trip(STEP+1)
    with pytest.raises(ValueError):
        world.trip(3*STEP)
    world.expires = {0: 2*STEP+43}
    world.advance(3*STEP)
    assert np.allclose(world.anchor, .02) and np.allclose(world.data.qpos[world.q], .06)
    assert [t for t, _ in world.seen] == [2*STEP, 2*STEP+43, 3*STEP]
    for (_, applied), expected in zip(world.seen, (0., -1.5, -2.1), strict=True):
        forces = np.zeros(18)
        forces[world.v[0]] = expected
        assert applied == pytest.approx(forces)
    assert not world.data.qfrc_applied.any() and not world.data.xfrc_applied.any()
    assert np.array_equal(world.data.ctrl, np.arange(12.))


@pytest.mark.parametrize("field", ["qfrc_applied", "xfrc_applied"])
def test_external_support_is_not_silently_added(world, field):
    world.trip(world.now)
    getattr(world.data, field).flat[0] = 1.
    with pytest.raises(ValueError, match="external load"):
        world.advance(world.now+STEP)


def test_integration_failure_clears_reaction(world, monkeypatch):
    world.trip(world.now)

    def fail(w, end):
        if end == w.now:
            return
        assert w.data.qfrc_applied.any()
        raise RuntimeError("solver failure")

    monkeypatch.setattr(StopWorld, "advance", fail)
    world.data.qvel[world.v] = 1.
    with pytest.raises(RuntimeError, match="solver failure"):
        world.advance(world.now+STEP)
    assert not world.data.qfrc_applied.any() and not world.reactions


def test_do_not_wrap_minimum_signed_angle():
    model = Catch()
    force = model.torque(np.full(12, -128, dtype=np.int8), np.zeros(12))
    assert np.array_equal(force, np.full(12, model.cap))


@pytest.mark.parametrize("dtype", [bool, complex])
def test_reject_non_mechanical_torque_types(recorded, dtype):
    trace, detected, catch = recorded
    trace["catch_nm"] = trace["catch_nm"].astype(dtype)
    with pytest.raises(ValueError, match="invalid catch torque"):
        audit_catch(trace, detected, catch)


def batch():
    from m271_trial import CASES, CONTROLS

    cases = {}
    for name, spec in CASES.items():
        cases[name] = dict(spec=asdict(spec), physics_sha256=name, bus_sha256=spec.fault,
                           observer=dict(state="UNSAFE" if name in CONTROLS else "SUPPORTED"),
                           metrics=dict(trunk_contact=name in ("brake_only", "rail_only")),
                           catch=dict(saturated_steps=1) if spec.catch else None)
    return dict(R7=cases, PCBA=deepcopy(cases))


@pytest.mark.parametrize("problem", ["board", "missing", "joint", "control", "limit", "traffic", "setup", "verdict"])
def test_reject_incomplete_or_unmatched_comparisons(problem):
    from m271_trial import check_batch

    trials = batch()
    check_batch(trials)
    cases = trials["PCBA"]
    if problem == "board":
        del trials["R7"]
    if problem == "missing":
        del cases["estop"]
    if problem == "joint":
        cases["disconnect"]["physics_sha256"] = "another run"
    if problem == "control":
        cases["brake_only"]["metrics"]["trunk_contact"] = False
    if problem == "limit":
        cases["weak"]["catch"]["saturated_steps"] = 0
    if problem == "traffic":
        cases["crc_0kg_fwd_0ms"]["bus_sha256"] = "new target"
    if problem == "setup":
        cases["late"]["spec"]["catch"]["delay_us"] = 10000
    if problem == "verdict":
        cases["estop"]["observer"]["state"] = "UNSAFE"
    with pytest.raises(ValueError):
        check_batch(trials)
