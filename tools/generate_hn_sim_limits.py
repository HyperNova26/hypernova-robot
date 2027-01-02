#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Generate integer IF-12 limits from the same pinned SIM profile used for M18."""
from fractions import Fraction
from pathlib import Path
import sys

from m18_joint_ranges import SLOTS, mrad, profile, require
from hn_policy.limits import sim_measurement_limits


def render():
    config = profile()  # Also verifies the exact v0.1 file digest.
    require(config["scope"]["hardware_approved"] is False, "expected SIM profile")
    actuator, control = config["actuator"], config["reference_control"]
    coupled = config["coupled_front_thigh"]
    require(coupled["legs"] == ["FL", "FR"], "unexpected coupling")
    slope = Fraction(str(coupled["slope"]))
    kp = Fraction(str(control["kp_Nm_per_rad"])) * 100
    require(kp.denominator == 1, "non-integral IF-12 gain")
    rows, samples = [], []
    for name in SLOTS:
        lo, hi = map(mrad, config["joints"][name]["command_rad"])
        rows.append(f"    {{{lo}, {hi}}}, /* {name} */")
    bounds, speed, effort, velocity, delta_error = sim_measurement_limits()
    nominal = ", ".join(str(mrad(config["joints"][name]["nominal_rad"])) for name in SLOTS)
    for name, (lo, hi) in zip(SLOTS, bounds, strict=True):
        samples.append(f"    {{{lo}, {hi}}}, /* {name} */")
    return f"""/* Generated from {config['profile_id']} for simulation only. */
#ifdef HN_L3_SIM_DRIVE
#define HN_SIM_BOOTSTRAP_POSITION_MRAD {{{nominal}}}
#endif
static const int16_t position_mrad[][2] = {{
{chr(10).join(rows)}
}};
static const int16_t measured_mrad[][2] = {{
{chr(10).join(samples)}
}};
enum {{
    MEASURED_SPEED_MRAD_S = {speed}, MEASURED_EFFORT_MNM = {effort},
    MAX_VELOCITY_MRAD_S = {velocity}, DELTA_ERROR_NRAD = {delta_error},
    MAX_EFFORT_MNM = {mrad(actuator['simulation_peak_effort_Nm'])},
    MAX_KP_CENTI = {int(kp)}, MAX_KD_MILLI = {mrad(control['kd_Nm_s_per_rad'])},
    THIGH_SCALE = {slope.denominator}, HIP_SCALE = {slope.numerator},
    FRONT_BOUND = {slope.denominator * mrad(coupled['command_intercept_rad'])}
}};
"""


if __name__ == "__main__":
    Path(sys.argv[1]).write_text(render(), encoding="ascii")
