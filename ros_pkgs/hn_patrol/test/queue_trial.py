# SPDX-License-Identifier: Apache-2.0
"""One SIM owner, one physical timeline, two separately approved patrol jobs."""
from robustness_trial import require


START_SOC = .145
CASES = ("complete", "stall")


class QueueTrial:
    def __init__(self, case):
        require(case in CASES, "invalid M20 run")
        self.case = case
        self.runs = []
        self.first_pose = None

    def configure(self, world):
        # Set the pack once before M1 readiness. Never replace it at the handoff.
        world.devices.power.percentage = START_SOC
        world.charge_stalled = self.case == "stall"

    def enqueue(self, client, world):
        patrol = world.driver.patrol
        self.first_pose = [world.x, world.y]
        routes = []
        for index in range(3 if self.case == "stall" else 2):
            saved = client.command("save", name=f"M20 {self.case} {index+1}",
                                   points=patrol.map.demo_points()[0])
            client.command("approve", **saved)
            routes.append(saved["route_id"])
        # Both later jobs become due while the first is still moving.
        now = patrol.clock()
        for i, route_id in enumerate(routes):
            client.command("enqueue", route_id=route_id, scheduled_at=now+5*i)

    def record(self, sample, world):
        patrol = world.driver.patrol
        s = patrol.state
        if s["run_id"] and s["run_id"] not in self.runs:
            self.runs.append(s["run_id"])
        sample.update(item=s["item"] or 0, charge_item=s["charge_id"] or 0, queue_version=s["queue_version"],
                      pack_soc=world.devices.power.percentage, decision_soc=patrol.obs.soc,
                      docked=world.docked, charging=world.charging, torque=world.gait.data.ctrl.copy(),
                      observed_at=patrol._observed_at)

    def done(self, s, k, blocked):
        if blocked is not None:
            # Keep a full second after a hold to observe current-off and release.
            return k >= blocked+50
        return len(self.runs) >= 2 and not s["run_id"]

    def evidence(self):
        return dict(case=self.case, run_ids=self.runs, start_xy=self.first_pose, start_soc=START_SOC)

    def report(self, patrol):
        return dict(reports=[patrol.report(run) for run in self.runs],
                    queue=patrol.rows("SELECT * FROM queue_items ORDER BY id"),
                    state={key: patrol.state[key] for key in (
                        "phase", "queue_state", "reason", "run_id", "item", "charge_id", "queue_version")})
