# SPDX-License-Identifier: Apache-2.0
"""A final veto can end a SIM trial but never supply authority or a healthy stop."""
from types import SimpleNamespace as NS

import pytest

from m23_loop import ALL
from m23_world import PERIOD
from m26_loop import ZERO
from m35_drive import PolicyDrive


@pytest.fixture
def stopped():
    d = PolicyDrive.__new__(PolicyDrive)
    d.event, d.seq = 1_000_000, 42
    d.now = d.last_sample = d.last_grid = d.event + 250*PERIOD
    d._veto = d.event, d.seq-1, d.now
    d.final_veto_reason, d.fault = "SHORT_LEASE", "POLICY_REFUSED"
    d.session = NS(control=NS(session=NS(bound=False), pending=None))
    d.monitored, d.quiet, d.hold_timed_out = True, 401, False
    d.command, d.support_failure, d.world = ZERO, "", object()
    d.halt = dict(ok=True, stop=14, accepted=41, confirmed=41, completed=250, motion_state=2,
                  failed_slot=255, detail=0, fresh_axes=ALL, fault_axes=0, local_active=True,
                  inhibited=False, brake_sent=0, brake_answered=0, brake_failed=0, catch_requested=False,
                  restart_allowed=False, support_confirmed=False)
    assert d.final_veto_stop_confirmed() and not d.still
    return d


@pytest.mark.parametrize("key,value", [
    ("ok", False), ("stop", 2), ("accepted", 42), ("confirmed", 40), ("completed", 249),
    ("motion_state", 1), ("fresh_axes", ALL-1), ("fault_axes", 1), ("local_active", False),
    ("inhibited", True), ("brake_sent", ALL), ("brake_answered", ALL), ("brake_failed", 1),
    ("failed_slot", 11), ("detail", 1), ("catch_requested", True), ("restart_allowed", True),
    ("support_confirmed", True),
])
def test_independent_support_cannot_replace_local_evidence(stopped, key, value):
    stopped.halt[key] = value
    assert stopped.stop_observation()["state"] == "SUPPORTED"
    assert not stopped.final_veto_stop_confirmed()
    del stopped.halt[key]
    assert not stopped.final_veto_stop_confirmed()


@pytest.mark.parametrize("change", [
    dict(quiet=400), dict(hold_timed_out=True), dict(support_failure="INVALID"),
    dict(last_sample=5_999_999), dict(last_grid=5_998_750), dict(now=6_020_000),
    dict(_veto=None), dict(final_veto_reason=None), dict(monitored=False),
    dict(fault="UNSUPPORTED_MOTION"), dict(command=(.3, 0., 0.)),
])
def test_local_hold_alone_cannot_certify_a_veto_stop(stopped, change):
    vars(stopped).update(change)
    assert not stopped.final_veto_stop_confirmed()


def test_pending_or_rebound_authority_is_not_terminal(stopped):
    stopped.session.control.pending = object()
    assert not stopped.final_veto_stop_confirmed()
    stopped.session.control.pending = None
    stopped.session.control.session.bound = True
    assert not stopped.final_veto_stop_confirmed()
