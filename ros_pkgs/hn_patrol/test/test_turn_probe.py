# SPDX-License-Identifier: Apache-2.0
"""A turn comparison must not include the braking command or a lost grant."""
import numpy as np
import pytest

from turn_probe import TICKS, turn_window


@pytest.mark.parametrize("bad", [None, "recovery", "repeated", "motion", "blend", "unwatched", "expired",
                                 "phase", "partial", "other", "nan"])
def test_only_continuous_in_place_return_turn_is_eligible(bad):
    k = TICKS + 2
    r = dict(case="library", passed=False, last_reason="NO_PROGRESS", held_step=k,
             phases=[dict(phase="NAV", goal="HOME", step=1), dict(phase="HELD", step=k)])
    a = dict(policy_input=np.zeros((k+3, 3)), stand_blend=np.zeros(k+3), lease_watched=np.ones(k+3, bool),
             lease_latched=np.zeros(k+3, bool))
    a["policy_input"][3:k+1, 2] = -.92
    if bad == "recovery":
        a["policy_input"][k+2, 2] = .1
    elif bad == "repeated":
        a["policy_input"][k, 2] = -.5
    elif bad == "motion":
        a["policy_input"][5, 0] = .05
    elif bad == "blend":
        a["stand_blend"][3] = .04
    elif bad == "unwatched":
        a["lease_watched"][3] = False
    elif bad == "expired":
        a["lease_latched"][k] = True
    elif bad == "phase":
        r["phases"][0]["goal"] = "W2"
    elif bad == "partial":
        r["phases"][0]["step"] = 3
    elif bad == "other":
        r["last_reason"] = "MOTION_LEASE_EXPIRED"
    elif bad == "nan":
        a["policy_input"][9, 2] = np.nan
    a["command"] = a["policy_input"].copy()
    if bad is None:
        assert turn_window(r, a) == (3, -.92)
    else:
        with pytest.raises(ValueError):
            turn_window(r, a)
