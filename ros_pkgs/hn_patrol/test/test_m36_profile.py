# SPDX-License-Identifier: Apache-2.0
import json

import pytest
from m36_profile import Profile


def test_bridge_and_actor_are_explicit_sim_choices(tmp_path):
    assert Profile().bridge == "loop_bridge"
    for policy in ("CampusTrot", "OmniTrot", "HYPER4999"):
        (tmp_path/"m32-inputs.json").write_text(json.dumps(dict(profile="M36", board="L3_SIM", policy=policy)))
        assert Profile.read(tmp_path) == Profile("L3_SIM", policy)
        assert Profile.read(tmp_path).bridge == "loop_bridge_l3"


@pytest.mark.parametrize("board,policy", [("REAL", "CampusTrot"), ("L3", "OmniTrot"),
                                           ("L3_SIM", "unknown"), ("R7", "../model.py")])
def test_refuse_unbound_profile(board, policy):
    with pytest.raises(ValueError):
        Profile(board, policy)
