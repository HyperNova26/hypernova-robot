# SPDX-License-Identifier: Apache-2.0
"""Assemble the 12-axis HYPER model and the PAIR360 terrain for the SIM plant."""
import re

import mujoco as mj
import numpy as np

# Also consumed by the firmware world when it loads the matching robot model.
from policy_io import load_policy_io


def assemble(io, urdf, scene, start, *, refine=False):
    """Match 44c6847 play_mujoco and M5's solver settings, with real campus hfields."""
    terrain = mj.MjSpec.from_file(str(scene))
    terrain.compiler.inertiafromgeom = mj.mjtInertiaFromGeom.mjINERTIAFROMGEOM_FALSE
    friction = [.85, .005, .0001]
    for geom in terrain.geoms:
        geom.friction = friction
    model = terrain.compile()
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    distance = mj.mj_ray(model, data, np.array([*start, 60.]), np.array([0., 0., -1.]),
                         np.array([1, 0, 0, 0, 0, 0], np.uint8), 1, -1, np.zeros(1, np.int32))
    if distance < 0 or model.nhfield != 2:
        raise ValueError("campus ground or obstacle hfield missing")
    # The v1 visual mesh exceeds MuJoCo's triangle limit. Keep collision geometry.
    xml = re.sub(r"<mujoco>.*?</mujoco>", "", urdf.read_text(), flags=re.S)
    block = f'<mujoco><compiler meshdir="{urdf.parent}" strippath="false" discardvisual="true"/></mujoco>'
    robot = mj.MjSpec.from_string(re.sub(r"(<robot\b[^>]*>)", lambda m: m[1] + block, xml, count=1))
    robot.compiler.fusestatic = False
    robot.compiler.inertiafromgeom = terrain.compiler.inertiafromgeom
    if refine:
        from sim_models.refine_geometry import refine_collisions
        refine_collisions(robot, urdf)
    for geom in robot.geoms:
        geom.group = 1
        if geom.contype or geom.conaffinity:
            geom.contype = geom.conaffinity = 1
            geom.friction = friction
    for joint in robot.joints:
        joint.damping = np.zeros_like(joint.damping)
        joint.frictionloss = joint.armature = 0.
    body = robot.body(io.root_link)
    body.add_freejoint()
    frame = terrain.worldbody.add_frame(pos=[*start, 60. - distance + .40])
    frame.attach_body(body, "hn_", "")
    for name, effort in zip(io.joints, io.effort_limit):
        motor = terrain.add_actuator(name=name, target="hn_" + name, trntype=mj.mjtTrn.mjTRN_JOINT)
        motor.gaintype, motor.biastype = mj.mjtGain.mjGAIN_FIXED, mj.mjtBias.mjBIAS_NONE
        motor.gainprm[0] = 1.
        motor.ctrllimited, motor.ctrlrange = 1, [-float(effort), float(effort)]
    model = terrain.compile()
    model.opt.timestep = io.sim_dt / 4
    model.geom_solref[:] = [.002, 1]
    model.geom_solimp[:, :3] = [.99, .999, .001]
    if (model.nq, model.nv, model.nu, model.opt.timestep, io.policy_dt) != (19, 18, 12, .00125, .02):
        raise ValueError("expected one 12-axis HYPER at 800/50 Hz")
    return model
