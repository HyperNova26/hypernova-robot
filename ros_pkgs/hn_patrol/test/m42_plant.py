# SPDX-License-Identifier: Apache-2.0
"""Three surveyed SIM beacons and a single faulty odometry sample on the M36 plant."""
import math
import socket

from hn_patrol.perception import Perception
from m36_plant import PatrolRig, RangeSensors
from sensor_plant import dock_prior

ANCHORS = {"A": (-49.5, 118.6), "B": (-47., 118.6), "C": (-48.2, 121.)}


class SurveySensors(RangeSensors):
    def read(self, drive):
        twist, scan = super().read(drive)
        self.landmarks = []
        if scan is not None:
            x, y, yaw = self.pose.tolist()
            c, s = math.cos(yaw), math.sin(yaw)
            for name, (px, py) in ANCHORS.items():
                dx, dy = px-x, py-y
                if math.hypot(dx, dy) <= 3.:
                    bias = .15 if self.case == "mismatch" and name == "A" else 0.
                    self.landmarks.append([name, round(c*dx+s*dy+bias, 3), round(c*dy-s*dx, 3)])
        return twist, scan


class FaultFixture(Perception):
    pending = injected = spike = False

    def measure(self, t, twist, scan):
        self.spike = self.pending and not self.injected and scan is not None
        if self.spike:
            self.injected = True
            twist = (2., 0., 0.)
        return super().measure(t, twist, scan)


class RecoveryRig(PatrolRig):
    def __init__(self, stack, campus, case, *args, **kwargs):
        super().__init__(stack, campus, case, *args, **kwargs)
        self.recorded = kwargs["record"]
        self._plant = SurveySensors(campus, case)
        self.estimator = FaultFixture(campus, dock_prior(campus), bidirectional=True)
        parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.review_socket = stack.enter_context(parent)
        self.review_socket.setblocking(False)
        self.recovery_fd = stack.enter_context(child).fileno()

    def terminal(self, d, intent, fault):
        # Like a corridor stop, localization loss withdraws velocity while the
        # same simulated MCU maintains support. Never mask a drive fault.
        return super().terminal(d, intent, "" if fault == "LOCALIZATION_LOST" else fault)

    def integrate(self, world, cmd, intent, fault):
        drive = self.drive
        self.estimator.pending = (self.recorded and drive.first is not None
                                  and drive.now - drive.first >= 800_000)
        fault = super().integrate(world, cmd, intent, fault)
        self.landmarks = self._plant.landmarks
        return fault

    def record(self, world, intent, before):
        d = world.driver
        if d:
            p = d.patrol
            self.decision.update(odom_spike=self.estimator.spike, landmarks=self.landmarks,
                                 lost=bool(p.state.get("lost")), position_samples=p.position.samples,
                                 position_confirmed=bool(p.state.get("confirmed_position")),
                                 m1_eligible=d.assessment.eligible, m1_reason=d.assessment.reason,
                                 recovery_reason=p.position.reason)
        super().record(world, intent, before)
