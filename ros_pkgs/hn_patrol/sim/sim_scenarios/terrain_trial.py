# SPDX-License-Identifier: Apache-2.0
"""Opt-in M13 perturbations for a freshly assembled, isolated MuJoCo model."""
from numbers import Integral, Real

import numpy as np


BASE_FRICTION = .85
# Full lengths in the trunk's inertial principal frame, centred at its COM.
BOX_M = (.08, .12, .20)


def configure(model, body_id, friction=BASE_FRICTION, payload_kg=0.):
    """Configure once, before creating the simulation's MjData. No new collision shape."""
    import mujoco as mj

    for value, options in ((friction, (BASE_FRICTION, .55)), (payload_kg, (0., 1.))):
        if isinstance(value, bool) or not isinstance(value, Real) or value not in options:
            raise ValueError("expected M13 friction 0.85/0.55 and payload 0/1 kg")
    if (not isinstance(body_id, Integral) or isinstance(body_id, bool) or not 0 < body_id < model.nbody
            or model.body_parentid[body_id] != 0 or model.body_jntnum[body_id] != 1
            or model.jnt_type[model.body_jntadr[body_id]] != mj.mjtJoint.mjJNT_FREE):
        raise ValueError("expected the free trunk body")
    active = (model.geom_contype != 0) | (model.geom_conaffinity != 0)
    owners = model.geom_bodyid[active]
    if (model.npair or model.opt.enableflags & mj.mjtEnableBit.mjENBL_OVERRIDE
            or not np.any(owners == 0) or not np.any(owners != 0)
            or not np.all(model.geom_friction[active, 0] == BASE_FRICTION)):
        raise ValueError("expected baseline ground and robot friction without contact overrides")

    def observe():
        sliding = model.geom_friction[active, 0]
        if not np.all(sliding == sliding[0]):
            raise ValueError("inconsistent sliding friction")
        return dict(body_mass_kg=float(model.body_mass[body_id]),
                    total_mass_kg=float(mj.mj_getTotalmass(model)),
                    body_inertia_kg_m2=model.body_inertia[body_id].tolist(),
                    sliding_friction=float(sliding[0]))

    before = observe()
    if friction != BASE_FRICTION:
        # MuJoCo mixes equal-priority geoms by maximum, so change both sides.
        model.geom_friction[active, 0] = friction
    if payload_kg:
        # The two COMs and the two principal frames coincide.
        x2, y2, z2 = np.square(BOX_M)
        model.body_inertia[body_id] += payload_kg / 12 * np.array([y2 + z2, x2 + z2, x2 + y2])
        model.body_mass[body_id] += payload_kg
        mj.mj_setConst(model, mj.MjData(model))
    return dict(before=before, after=observe(), friction=float(friction), payload_kg=float(payload_kg),
                payload_box_principal_m=list(BOX_M), hardware_approved=False)


def check_contacts(model, data, friction, foot_body_ids):
    """Count active foot/world constraints and check both tangential coefficients."""
    count = 0
    for contact in data.contact:
        if contact.efc_address < 0:
            continue
        a, b = model.geom_bodyid[contact.geom]
        if (a == 0 and b in foot_body_ids) or (b == 0 and a in foot_body_ids):
            if contact.dim < 3 or not (contact.friction[0] == contact.friction[1] == friction):
                raise ValueError("effective foot/ground sliding friction mismatch")
            count += 1
    return count
