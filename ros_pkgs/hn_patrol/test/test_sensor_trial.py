# SPDX-License-Identifier: Apache-2.0
"""M13 gyro regression tests. No simulator, ROS or physical sensors."""
import json

import numpy as np
import pytest

from sensor_trial import GyroNoise


def test_gyro_is_an_independent_actor_input_without_changing_truth():
    # A view stands in for a body-rate slice of the simulator's velocity array.
    truth = np.arange(6, dtype=float)
    state = dict(base_ang_vel_b=truth[3:], base_lin_vel_b=truth[:3])
    gyro = GyroNoise(.03, 13)
    sample = gyro.sample(state)
    first = gyro.last
    np.testing.assert_allclose(first, [.05480269679872269, -.09, .028741919259265405],
                               rtol=0, atol=1e-15)
    assert sample is not state and sample["base_lin_vel_b"] is state["base_lin_vel_b"]
    np.testing.assert_array_equal(sample["base_ang_vel_b"], truth[3:] + first)
    sample["base_ang_vel_b"][:] = 0.
    gyro.sample(state)
    np.testing.assert_array_equal(truth, np.arange(6))
    assert first[1] == -.09 and not np.shares_memory(first, gyro.last)


@pytest.mark.parametrize("seed", [13, 37])
@pytest.mark.parametrize("sigma", [0., .03])
def test_recording_after_warmup_matches_offline_generator(seed, sigma, tmp_path):
    gyro = GyroNoise(sigma, seed)
    state = dict(base_ang_vel_b=[.2, -.1, 0.])
    warmup, n = 181, 1024
    rows = []
    for k in range(warmup+n):
        sample = gyro.sample(state)
        if not sigma:
            np.testing.assert_array_equal(sample["base_ang_vel_b"], state["base_ang_vel_b"])
        if k >= warmup:
            rows.append(gyro.last)
    path = tmp_path / "trace.npz"
    np.savez_compressed(path, noise=rows)
    with np.load(path, allow_pickle=False) as saved:
        noise = saved["noise"]
    before = noise.copy()
    result = GyroNoise(sigma, seed).verify(noise, warmup)
    assert json.loads(json.dumps(result, allow_nan=False)) == result == gyro.verify(noise, warmup)
    assert result["samples"] == n and result["sequence_match"]
    np.testing.assert_array_equal(noise, before)
    independent = np.random.Generator(np.random.PCG64(seed)).standard_normal((warmup+n+1, 3))
    expected = np.clip(independent, -3., 3.) * sigma
    np.testing.assert_array_equal(noise, expected[warmup:-1])
    assert result["peak_abs_rad_s"] == 3*sigma
    assert result["clipped_axes"] == (np.count_nonzero(abs(independent[warmup:-1]) > 3.) if sigma else 0)
    gyro.sample(state)
    np.testing.assert_array_equal(gyro.last, expected[-1])


def test_misaligned_seed_offset_or_sample_is_rejected():
    trial = GyroNoise(.03, 13)
    values = np.random.default_rng(13).normal(0., .03, (5, 3)).clip(-.09, .09)[1:]
    for other, warmup in ((GyroNoise(.03, 37), 1), (trial, 0), (GyroNoise(0., 13), 1)):
        with pytest.raises(ValueError, match="sequence mismatch"):
            other.verify(values, warmup)
    values[2, 1] = np.nextafter(values[2, 1], 0.)
    with pytest.raises(ValueError, match="sequence mismatch"):
        trial.verify(values, 1)


@pytest.mark.parametrize("sigma,seed", [(.01, 13), (True, 13), (float("nan"), 13), (.03, 0), (.03, 13.)])
def test_only_fixed_sim_conditions(sigma, seed):
    with pytest.raises(ValueError):
        GyroNoise(sigma, seed)


def test_invalid_input_does_not_consume_a_sample():
    trial = GyroNoise(.03, 13)
    for bad in (None, [1., 2.], [1., 0., np.nan], ["0"]*3):
        with pytest.raises(ValueError):
            trial.sample(dict(base_ang_vel_b=bad))
    trial.sample(dict(base_ang_vel_b=[0.]*3))
    trial.verify([trial.last], 0)
    for noise, warmup in (([], 0), (np.zeros((2, 1)), 0), ([[np.inf]*3], 0),
                          ([trial.last], -1), ([trial.last], False), ([trial.last], 5001)):
        with pytest.raises(ValueError):
            trial.verify(noise, warmup)
