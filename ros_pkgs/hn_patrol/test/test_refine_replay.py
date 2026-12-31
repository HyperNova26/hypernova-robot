# SPDX-License-Identifier: Apache-2.0
"""Exercise the offline replay boundary with recorded samples in place of MuJoCo."""
import json
import sys
from types import SimpleNamespace as Fields

import numpy as np
import pytest

import library_replay
import state_service
import turn_trial
from test_settle_audit import recording, save


def run(tmp_path, monkeypatch, version=17, fault=None):
    path, r, a, mission = recording(tmp_path / "case")
    n = r["step_count"]
    if version >= 16:
        r["turn"] = turn_trial.PROFILE
        a.update(turn_request=a["command"].copy(), turn_tick=np.zeros(n, int), foot_mask=np.ones(n, int))
    if version == 17:
        from refine_geometry import GEOMETRY
        r["refine"] = dict(geometry=GEOMETRY, service=state_service.PROFILE)
        start = a["tick_ns"] + 20_000_000
        a.update(entered_ns=a["tick_ns"], spins=np.full(n, 6), service_prior=np.full(n, 6),
                 service_polls=np.zeros(n, int), service_start_ns=start, service_end_ns=start,
                 service_budget_hit=np.zeros(n, bool))
    if fault in ("refine", "turn", "robustness", "timing"):
        del r[fault]
    elif fault in ("geometry", "service"):
        r["refine"][fault] = {}
    elif fault == "wait":
        r["settle"]["wait_ticks"] = 10
    elif fault == "polls":
        a["service_polls"][1] += 1
    elif fault == "missing_poll":
        del a["service_polls"]
    elif fault == "request":
        a["turn_request"][7, 0] = .45
    save(path, r, a, mission)
    assets = json.loads((path / "assets.json").read_text())
    monkeypatch.setattr(library_replay, "validate_assets", lambda *_: assets)

    class Model:
        def __init__(self, *args, trial, refine, settle_wait, **kwargs):
            assert refine is (version == 17) and settle_wait == 5
            self.refine = not refine if fault == "model" else refine
            self.io = Fields(joints=r["joint_order"], foot_links=turn_trial.PROFILE["feet"])
            self.audit = Fields(digest=r["audit"]["sha256"], observed={}, substeps=0, summary=lambda: r["audit"])
            self.trial = trial
            trial.plant = r["robustness"]["plant"]
            self.self_contacts, self.contact_examples = 0, []

        def step(self, command, *, verifying):
            k = self.audit.substeps // 16
            assert np.array_equal(command, a["policy_input"][k]) and verifying == a["settle_verify"][k]
            self.audit.substeps += 16
            self.stand_blend, self.still = a["stand_blend"][k], a["joint_dwell"][k]
            self.pos, self.raw, self.target = a["xyz"][k], a["raw"][k], a["target"][k]
            self.data = Fields(qpos=np.r_[self.pos, a["quat"][k]])
            self.trial.gyro.last, self.trial.gyro_input = a["gyro_noise"][k], a["gyro_input"][k]
            self.trial.contacts = a["foot_contacts"][k]
            return dict(joint_pos=a["q"][k], joint_vel=a["dq"][k], base_lin_vel_b=a["velocity"][k],
                        base_ang_vel_b=a["omega"][k], command=np.zeros(3) if fault == "input" else command)

    monkeypatch.setitem(sys.modules, "mujoco_gait", Fields(Gait=Model))
    monkeypatch.setattr(turn_trial, "support", lambda _: 1)
    return library_replay.replay(tmp_path, tmp_path, path)


@pytest.mark.parametrize("version", [15, 16, 17])
def test_only_refined_recordings_select_refined_geometry(tmp_path, monkeypatch, version):
    result = run(tmp_path, monkeypatch, version)
    assert result["replay_match"] and ("refine" in result) == (version == 17)
    assert result["physics_steps"] == result["mission_steps"] * 16
    assert not result["hardware_approved"] and not result["policy_approved"]


@pytest.mark.parametrize("fault,error", [
    ("refine", "missing M17"), ("turn", "wrong M17"), ("robustness", "unexpected campus gait"),
    ("timing", "wrong M16"), ("geometry", "wrong M17"), ("service", "wrong M17"),
    ("wait", "wrong M16"), ("polls", "spin counts"), ("missing_poll", "missing M17 service"),
    ("request", "wrong applied turn"), ("model", "collision geometry"), ("input", "signal command"),
])
def test_incompatible_service_geometry_or_input_cannot_replay(tmp_path, monkeypatch, fault, error):
    with pytest.raises(ValueError, match=error):
        run(tmp_path, monkeypatch, fault=fault)
