# SPDX-License-Identifier: Apache-2.0
"""Boundary tests plus a pinned integration run when M6_SIM_ROOT is supplied."""
import json
import os
from pathlib import Path

import numpy as np
import pytest

from m6_sim.physics import observation_scenarios, run_scenarios, stop_evidence


def quiet(n=26):
    return np.arange(n) * 20_000, np.zeros((n, 3)), np.zeros((n, 12))


def test_elapsed_time_not_sample_count():
    t, body, dq = quiet()
    body[:, 0] = .0199
    body[:, 2] = -.0499
    dq[:, :] = -.02
    assert stop_evidence(t, body, dq)['first_confirmed_s'] == .5
    t[-1] -= 1
    assert stop_evidence(t, body, dq)['state'] == 'DWELL_PENDING'


@pytest.mark.parametrize('velocity', [(.02, 0, 0), (0, -.02, 0), (.015, .015, 0), (0, 0, -.05)])
def test_horizontal_norm_and_absolute_yaw_limits_are_strict(velocity):
    t, body, dq = quiet()
    body[-1] = velocity
    assert stop_evidence(t, body, dq)['state'] == 'MOVING'


@pytest.mark.parametrize('axis', range(12))
def test_each_axis_can_break_dwell_and_lost_feedback_revokes_stop(axis):
    t, body, dq = quiet(53)
    dq[25, axis] = -.02001
    dq[-1, axis] = np.nan
    result = stop_evidence(t, body, dq)
    assert result['first_confirmed_s'] == 1.02
    assert not result['stop_confirmed'] and result['state'] == 'UNKNOWN'
    assert result['invalid_joint_samples'] == 1


@pytest.mark.parametrize('key,ttl', [('body_us', 200_000), ('joints_us', 120_000)])
def test_source_age_strict_expiry_and_delayed_progress(key, ttl):
    t, body, dq = quiet(41)
    stamps = t + 1_000_000
    result = stop_evidence(stamps, body, dq, **{key: stamps - ttl + 1})
    assert result['stop_confirmed'] and result['first_confirmed_s'] == (500_000 + ttl) / 1e6
    for invalid in (stamps - ttl, stamps + 1, np.minimum(stamps, stamps[12])):
        bad = stop_evidence(stamps, body, dq, **{key: invalid})
        assert bad['state'] == 'UNKNOWN' and bad['first_confirmed_s'] is None


def test_gap_without_explicit_invalid_message_restarts_dwell():
    t, body, dq = quiet()
    t[-1] = t[-2] + 120_000
    result = stop_evidence(t, body, dq)
    assert result['longest_body_quiet_s'] == .6
    assert result['longest_both_quiet_s'] == .48
    assert result['first_confirmed_s'] is None


def test_reject_incomplete_arrays_and_rewound_receipt_clock():
    t, body, dq = quiet()
    with pytest.raises(ValueError):
        stop_evidence(t, body, dq[:, :11])
    with pytest.raises(ValueError):
        stop_evidence(t[::-1], body, dq)


def test_synthetic_evidence_is_disjoint_from_physics():
    cases = observation_scenarios()
    assert all(case['passed'] and not case['hardware_approved'] for case in cases.values())
    assert {name for name, case in cases.items() if case['stop_confirmed']} == {'stop_quiet_reference'}
    assert cases['stop_one_axis_noise']['longest_body_quiet_s'] == 1.
    assert cases['stop_one_axis_noise']['longest_both_quiet_s'] < .5
    json.dumps(cases, allow_nan=False)


@pytest.mark.skipif(not os.getenv('M6_SIM_ROOT'), reason='set M6_SIM_ROOT to prepared M3/M5 assets')
def test_pinned_actor_zero_velocity_request():
    scenarios = run_scenarios(Path(os.environ['M6_SIM_ROOT']))
    json.dumps(scenarios, allow_nan=False)
    for name in ('stop_forward', 'stop_turn'):
        result = scenarios[name]
        assert result['passed'] and not result['hardware_approved']
        assert result['policy_steps'] == 400 and result['physics_steps'] == 6400
        assert result['observation_s'] == 5. and not result['fell']
        assert not result['stop_confirmed'] and result['distance_until_confirmation_m'] is None
        assert result['observed_path_m'] >= result['peak_displacement_m'] > .01
        assert len(result['final_joint_rates_rad_s']) == 12
        audit = result['m3_target_check']
        assert not audit['enforced'] and audit['first_outside']['step'] == 5
        assert audit['raw_outside_steps'] > 0 and audit['outside_after_mrad_rounding'] > 0
    assert scenarios['stop_forward']['speed_at_request_m_s'] > .3
    assert scenarios['stop_turn']['yaw_rate_at_request_rad_s'] > .3
