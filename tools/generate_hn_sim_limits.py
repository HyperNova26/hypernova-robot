#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Generate integer IF-12 limits from the same pinned SIM profile used for M18."""
from fractions import Fraction
from pathlib import Path
import sys

from m18_joint_ranges import SLOTS, mrad, profile, require


def render():
    config = profile()  # Also verifies the exact v0.1 file digest.
    require(config["scope"]["hardware_approved"] is False, "expected SIM profile")
    actuator, control = config["actuator"], config["reference_control"]
    coupled = config["coupled_front_thigh"]
    require(coupled["legs"] == ["FL", "FR"], "unexpected coupling")
    slope = Fraction(str(coupled["slope"]))
    kp = Fraction(str(control["kp_Nm_per_rad"])) * 100
    require(kp.denominator == 1, "non-integral IF-12 gain")
    rows = []
    for name in SLOTS:
        lo, hi = map(mrad, config["joints"][name]["command_rad"])
        rows.append(f"    {{{lo}, {hi}}}, /* {name} */")
    return f"""/* Generated from {config['profile_id']} for simulation only. */
static const int16_t position_mrad[][2] = {{
{chr(10).join(rows)}
}};
enum {{
    MAX_VELOCITY_MRAD_S = {mrad(actuator['simulation_velocity_limit_rad_s'])},
    MAX_EFFORT_MNM = {mrad(actuator['simulation_peak_effort_Nm'])},
    MAX_KP_CENTI = {int(kp)}, MAX_KD_MILLI = {mrad(control['kd_Nm_s_per_rad'])},
    THIGH_SCALE = {slope.denominator}, HIP_SCALE = {slope.numerator},
    FRONT_BOUND = {slope.denominator * mrad(coupled['command_intercept_rad'])}
}};
"""


if __name__ == "__main__":
    Path(sys.argv[1]).write_text(render(), encoding="ascii")
