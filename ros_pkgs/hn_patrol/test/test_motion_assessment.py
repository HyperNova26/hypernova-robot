# SPDX-License-Identifier: Apache-2.0
"""The SIM guard owns eligibility. Diagnostics and receipt time cannot renew it."""
from types import SimpleNamespace

import pytest

from hn_patrol.assessment import Assessment


def sample(**changes):
    return SimpleNamespace(**(dict(version=1, sim_time_ns=20_000_000, assessed_steady_ms=1000,
                                   auto_eligible=True, teleop_eligible=True, held=False,
                                   estop_latched=False, stop_confirmed=True, reason="READY") | changes))


@pytest.mark.parametrize("changes", [
    dict(version=0), dict(version=2), dict(held=True), dict(estop_latched=True),
    dict(auto_eligible=False), dict(teleop_eligible=False), dict(sim_time_ns=0),
    dict(sim_time_ns=2**31 * 10**9), dict(assessed_steady_ms=0),
    dict(assessed_steady_ms=880), dict(assessed_steady_ms=1001),
])
def test_ready_text_never_overrides_a_veto(changes):
    assert not Assessment().receive(sample(**changes), 1000).current(1000)


def test_deadline_belongs_to_advancing_source_not_callback_or_label():
    a = Assessment().receive(sample(reason="표시 문구 변경"), 1050)
    assert a.current(1119) and not a.current(1120)
    assert a.receive(sample(assessed_steady_ms=1119), 1119) is a
    assert not a.receive(sample(sim_time_ns=1), 1050).current(1050)
    assert not a.receive(sample(sim_time_ns=30_000_000, assessed_steady_ms=999), 1050).current(1050)
    assert not a.receive(sample(held=True), 1050).receive(sample(), 1050).current(1050)


def test_held_may_be_at_rest_but_cannot_grant_motion():
    a = Assessment().receive(sample(held=True, estop_latched=True, reason="ESTOP"), 1000)
    assert a.stop_confirmed and a.estop_latched and not a.current(1000)
    moving = Assessment().receive(sample(stop_confirmed=False), 1000)
    assert moving.current(1000) and not moving.stop_confirmed
