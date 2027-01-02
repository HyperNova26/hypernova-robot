# SPDX-License-Identifier: Apache-2.0
"""Actual MuJoCo contact mixing and inertial constants on a tiny, asset-free model."""
import json

import numpy as np
import pytest

from sim_scenarios.terrain_trial import check_contacts, configure


mj = pytest.importorskip("mujoco")


def model(mass=2, inertia=".05 .04 .03"):
    return mj.MjModel.from_xml_string(f"""
    <mujoco>
      <default><geom friction=".85 .005 .0001"/></default>
      <worldbody>
        <geom name="ground" type="plane" size="3 3 .1"/>
        <geom name="visual" size=".01" contype="0" conaffinity="0" friction=".2 .01 .001"/>
        <body name="trunk" pos="0 0 .249">
          <freejoint/>
          <inertial pos=".01 0 .02" euler="15 20 30" mass="{mass}" diaginertia="{inertia}"/>
          <geom type="box" size=".12 .08 .04"/>
          <body name="foot" pos="0 0 -.2">
            <geom type="sphere" size=".05" mass=".1"/>
          </body>
        </body>
      </worldbody>
    </mujoco>""")


def test_default_preserves_compiled_model_and_dynamics():
    m, control = model(), model()
    trial = configure(m, m.body("trunk").id)
    assert trial["before"] == trial["after"] and not trial["hardware_approved"]
    d, ref = mj.MjData(m), mj.MjData(control)
    for _ in range(20):
        mj.mj_step(m, d)
        mj.mj_step(control, ref)
    np.testing.assert_array_equal(d.qpos, ref.qpos)
    np.testing.assert_array_equal(d.qvel, ref.qvel)


@pytest.mark.parametrize("friction", [.85, .55])
@pytest.mark.parametrize("payload", [0., 1.])
def test_effective_ground_contact_and_mass(friction, payload):
    m = model()
    feet = [m.body("foot").id]
    original = m.geom_friction.copy()
    trial = configure(m, m.body("trunk").id, friction, payload)
    json.dumps(trial, allow_nan=False)
    assert trial["before"]["sliding_friction"] == .85 and trial["after"]["sliding_friction"] == friction
    assert trial["after"]["body_mass_kg"] == 2 + payload
    assert trial["after"]["total_mass_kg"] == pytest.approx(2.1 + payload)
    np.testing.assert_array_equal(m.geom_friction[:, 1:], original[:, 1:])
    assert m.geom("visual").friction[0] == .2
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    assert check_contacts(m, d, friction, feet) == 1
    assert check_contacts(m, d, friction, [m.body("trunk").id]) == 0
    d.qpos[2] = 1.
    mj.mj_forward(m, d)
    assert check_contacts(m, d, friction, feet) == 0


def test_payload_matches_independently_compiled_principal_inertia():
    m = model()
    expected = model(3, ".054533333333333336 .043866666666666665 .031733333333333336")
    configure(m, m.body("trunk").id, payload_kg=1.)
    for key in ("body_ipos", "body_iquat", "body_inertia", "body_subtreemass", "body_invweight0", "dof_M0"):
        np.testing.assert_allclose(getattr(m, key), getattr(expected, key), rtol=1e-12, atol=1e-14)


def test_ground_only_change_would_leave_high_effective_friction():
    m = model()
    m.geom("ground").friction[0] = .55
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    feet = [m.body("foot").id]
    assert check_contacts(m, d, .85, feet) == 1
    with pytest.raises(ValueError, match="effective"):
        check_contacts(m, d, .55, feet)
    with pytest.raises(ValueError, match="baseline"):
        configure(m, m.body("trunk").id, .55, 1)


@pytest.mark.parametrize("body,friction,payload", [
    ("world", .55, 1), ("foot", .55, 1), ("trunk", .6, 1), ("trunk", float("nan"), 1),
    ("trunk", .55, True), ("trunk", .55, -1), ("trunk", .55, 2),
])
def test_bad_options_leave_model_unchanged(body, friction, payload):
    m = model()
    values = [m.geom_friction, m.body_mass, m.body_inertia]
    before = [a.copy() for a in values]
    with pytest.raises(ValueError):
        configure(m, m.body(body).id, friction, payload)
    for a, b in zip(values, before):
        np.testing.assert_array_equal(a, b)
