# SPDX-License-Identifier: Apache-2.0
"""M32. Carry one plant, pack and firmware boot through multiple web missions."""
from sim_models.integrated_plant import IntegratedRig
from steering_gait import SteeringTrot
from sim_scenarios.mission_routes import closed_approach, route, strip_path


class SystemRig(IntegratedRig):
    def __init__(self, *args, policy=None, m35=False, **kwargs):
        if policy is None and not m35:
            policy = SteeringTrot()
        super().__init__(*args, **kwargs, policy=policy, m35=m35)
        self.closure = self.closed_cell = None
        self.routes = [route(self.campus, i) for i in range(2)]
        self.panels = {(p["x"], p["y"]): level for (p,), level in zip(self.routes, (220, 40))}

    def path(self, goal):
        from hn_patrol.ros_nav import approved_path
        return approved_path(strip_path(self.campus, goal))

    def terminal(self, d, intent, fault):
        # A scheduled dwell, charge, pause or a latched pedestrian stop may
        # resume only via a fresh grant and measured standstill. Never revive
        # a motor fault, expired input or disconnected moving session.
        return bool(self.drive.first is not None and
                    (not intent["connected"] or self.drive.fault or (fault and fault != "OBSTACLE_BLOCKED")))

    def integrate(self, world, cmd, intent, fault):
        state = world.driver.patrol.state if world.driver else {}
        manual = world.manual
        injected = None
        if (self.case in ("mid", "blocked") and self.drive.first is not None
                and self.drive.now - self.drive.first == 1_500_000):
            # Perturb the pack sensor once. The patrol must learn about this
            # through M1 and reevaluate the remaining path with its own meter.
            world.devices.power.percentage = injected = .103
            if self.case == "blocked":
                self.closure, self.closed_cell = closed_approach(self.campus)
        if self.closure is not None:
            # The fixture has a single straight return strip. Test its
            # accessibility at the measured pose without changing the v3 map.
            world.driver.station_available = self.campus._clear(
                (world.x, world.y), self.campus.station, self.closure)
        result = super().integrate(world, cmd, intent, fault)
        self.decision.update(injected_soc=injected, closed_cell=self.closed_cell,
                             station_available=not world.driver or world.driver.station_available,
                             charge_id=state.get("charge_id"), item=state.get("item"), reason=state.get("reason"),
                             manual=manual.generation if manual else 0,
                             manual_until_ms=int(manual.app.motion*1000) if manual else 0,
                             manual_candidate=manual.candidate if manual else None)
        return result

    def record(self, world, intent, before):
        if self.case == "scan" and world.driver and world.driver.robot is not None:
            robot = world.driver.robot
            point = robot.pose.position
            self.decision["m1_pose"] = dict(validity=robot.pose_validity.value, xy=[point.x, point.y])
        self.decision.update(soc=world.devices.power.percentage, docked=world.docked, charging=world.charging)
        super().record(world, intent, before)
