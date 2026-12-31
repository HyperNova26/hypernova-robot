# SPDX-License-Identifier: Apache-2.0
"""Reject partial sweeps or a treated case with different bus traffic."""
from dataclasses import asdict
from copy import deepcopy

import pytest

from m271_trial import CASES, CONTROLS, check_batch


def batch():
    cases = {}
    for name, spec in CASES.items():
        cases[name] = dict(spec=asdict(spec), physics_sha256=name, bus_sha256=spec.fault,
                           observer=dict(state="UNSAFE" if name in CONTROLS else "SUPPORTED"),
                           metrics=dict(trunk_contact=name in ("brake_only", "rail_only")),
                           catch=dict(saturated_steps=1) if spec.catch else None)
    return dict(R7=cases, PCBA=deepcopy(cases))


@pytest.mark.parametrize("problem", ["board", "missing", "joint", "control", "limit", "traffic", "setup", "verdict"])
def test_reject_incomplete_or_unmatched_comparisons(problem):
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
