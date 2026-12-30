# SPDX-License-Identifier: Apache-2.0
"""M13 SIM-only body gyro perturbation for the policy observation."""
import numpy as np


class GyroNoise:
    """Draw once per 50 Hz tick, including warmup and stand, before actor selection."""

    def __init__(self, sigma, seed):
        if type(sigma) not in (int, float) or sigma not in (0., .03):
            raise ValueError("expected gyro sigma 0 or 0.03 rad/s")
        if type(seed) is not int or seed not in (13, 37):
            raise ValueError("expected gyro seed 13 or 37")
        self.sigma, self.seed = float(sigma), seed
        self._rng = np.random.Generator(np.random.PCG64(seed))
        self.last = np.zeros(3)

    def _draw(self, rng, count):
        raw = rng.normal(0., self.sigma, size=(count, 3))
        return np.clip(raw, -3*self.sigma, 3*self.sigma, out=raw)

    def sample(self, state):
        """Return a shallow state copy with a separate gyro vector in rad/s."""
        omega = np.asarray(state.get("base_ang_vel_b"))
        if omega.shape != (3,) or omega.dtype.kind not in "fiu" or not np.isfinite(omega).all():
            raise ValueError("expected three finite body gyro rates")
        self.last = self._draw(self._rng, 1)[0]
        return dict(state, base_ang_vel_b=omega + self.last)

    def verify(self, noise, warmup):
        """Compare logged xyz offsets to a fresh stream without advancing the trial."""
        if type(warmup) is not int or not 0 <= warmup <= 5000:  # Same startup bound as library_replay.
            raise ValueError("invalid gyro warmup length")
        values = np.asarray(noise)
        if (values.ndim != 2 or not len(values) or values.shape[1] != 3
                or values.dtype.kind not in "fiu" or not np.isfinite(values).all()):
            raise ValueError("expected a nonempty finite n x 3 gyro trace")
        rng = np.random.Generator(np.random.PCG64(self.seed))
        expected = self._draw(rng, warmup + len(values))[warmup:]
        if not np.array_equal(values, expected):
            raise ValueError("gyro sequence mismatch")
        peak = np.abs(expected)
        clipped = np.count_nonzero(peak == 3*self.sigma) if self.sigma else 0
        return dict(sigma_rad_s=self.sigma, seed=self.seed, warmup_steps=warmup, samples=len(values),
                    mean_rad_s=expected.mean(axis=0).tolist(),
                    rms_rad_s=np.sqrt(np.mean(expected**2, axis=0)).tolist(),
                    peak_abs_rad_s=float(peak.max()), clipped_axes=int(clipped), sequence_match=True)
