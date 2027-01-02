# SPDX-License-Identifier: Apache-2.0
"""M33 optical and six-direction SIM, one physical boot per trial."""
from sim_models.mission_plant import SystemRig
from sim_models.pilot_camera import Camera
from omni_gait import OmniTrot


class PilotRig(SystemRig):
    omni = True

    def __init__(self, *args, policy=None, **kwargs):
        super().__init__(*args, policy=policy if policy is not None else OmniTrot(), **kwargs)
        self.camera = Camera(self.campus.station)
        self.first_manual = None

    def record(self, world, intent, before):
        if world.manual and world.manual.generation and any(self.drive.command) and self.first_manual is None:
            self.first_manual = world.steps
        freeze = self.case == "freeze" and self.first_manual is not None and 28 <= world.steps-self.first_manual < 88
        self.camera.capture(world.steps, self._plant.pose, frozen=freeze)
        frame = self.camera.frame
        if world.driver and world.driver.robot is not None:
            d = world.driver
            stamp = d.robot.header.stamp
            o = d.observation()
            self.decision["m1"] = dict(sim_ns=stamp.sec*10**9+stamp.nanosec, received_ms=d.observed,
                                       pose=[o.x, o.y, o.yaw])
        self.decision.update(camera_step=frame and frame["step"], camera_ms=self.camera.stamp_ms,
                             camera_hash=frame and frame["sha256"],
                             viewed=world.manual.viewed if world.manual else None)
        super().record(world, intent, before)
