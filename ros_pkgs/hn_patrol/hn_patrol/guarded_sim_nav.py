# SPDX-License-Identifier: Apache-2.0
"""M5 binding for the pinned SimNav. No device transport or REAL mode."""
import os
import time

import numpy as np
from hn_sim_interfaces.msg import Motion
from sim_nav import SimNav

from .control import policy_input
from .velocity_lease import VelocityLease


DECISION = "/sim/m5/decision"


class GuardedSimNav(SimNav):
    """Keep the existing /cmd_vel ABI and require its independent lease at use."""

    inbox = None

    def __init__(self, *, run_id, mount_pos, mount_rot):
        if (os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
                or os.getenv("ROS_STATIC_PEERS") or not 0 < int(os.getenv("ROS_DOMAIN_ID", "0")) <= 232):
            raise ValueError("GuardedSimNav requires a dedicated localhost SIM domain")
        self.lease = VelocityLease(run_id)
        self._decision_ns = 0
        self._guard_gid = None
        super().__init__(mount_pos=mount_pos, mount_rot=mount_rot, cmd_timeout_s=.08)
        try:
            self.decision_reader = self._node.create_subscription(Motion, DECISION, self._on_motion, 10)
        except Exception:
            self.close()
            raise

    def _on_motion(self, msg):
        # Jazzy rclpy doesn't expose a publisher GID on each callback. Pin
        # the sole discovered endpoint for this run and require a new run
        # after a writer restart even if the ROS node name is unchanged.
        writers = self._node.get_publishers_info_by_topic(DECISION)
        with self._lock:
            if (len(writers) != 1 or writers[0].node_name != "hn_motion_guard"
                    or writers[0].node_namespace != "/"
                    or not writers[0].endpoint_gid):
                self.lease.revoke()
                return
            gid = bytes(writers[0].endpoint_gid)
            if self._guard_gid is not None and self._guard_gid != gid:
                self.lease.revoke()
                return
            self._guard_gid = gid
            seq = self.lease.seq
            received = time.monotonic_ns()
            self.lease.observe(msg, received // 1_000_000)
            if self.lease.seq != seq:
                self._decision_ns = received

    def command(self):
        return self.command_sample()[0]

    def publish_observation(self, t, points, obstacles, *, lost, acquired):
        """Keep the pinned DDS writers, without SimNav's unconditional TRACKING."""
        from hn_interfaces.msg import LocalizationStatus
        from sim_nav import LIDAR_FRAME, MAP_FRAME, _cloud, _stamp

        self._points.publish(_cloud(t, LIDAR_FRAME, points))
        self._obstacles.publish(_cloud(t, LIDAR_FRAME, points[obstacles]))
        status = LocalizationStatus()
        _stamp(status.header, t)
        status.header.frame_id = MAP_FRAME
        status.status = status.STATUS_LOST if lost else (status.STATUS_TRACKING if acquired else status.STATUS_ACQUIRING)
        self._loc_status.publish(status)
        self.n_scan += 1

    def command_sample(self):
        """Read the applied velocity and its lease timestamps atomically for SIM traces."""
        return self.command_with_generation()[:4]

    def command_with_generation(self):
        """Use the receiver generation under the same lock as the accepted Twist."""
        # Use the same lock as SimNav._on_cmd. A fresh Twist alone never
        # renews the deadline, even if it contains exactly the old velocity.
        with self._lock:
            now = time.monotonic_ns() / 1_000_000
            velocity = policy_input(self.lease, self._cmd, self._cmd_wall * 1000, now, closed=self._closed)
            command = np.asarray(velocity, dtype=np.float32)
            # M35 consumes the exact decision paired with this Twist, never
            # the potentially newer sample on the patrol's other subscription.
            lease = self.lease
            # Keep Motion receipt distinct from the compatibility Twist timestamp.
            self.sampled_decision_ns = self._decision_ns
            self.sampled_decision = dict(run_id=lease.run_id, generation=lease.generation, mode=lease.mode,
                                         seq=lease.seq, issued_ms=lease.issued, expires_ms=lease.expires,
                                         velocity=list(lease.velocity) if lease.velocity is not None else None,
                                         twist=list(map(float, self._cmd)), received_ms=max(0., self._cmd_wall * 1000),
                                         retired=lease.retired or self._closed)
            return command, now, self.lease.issued, self.lease.expires, self.lease.generation

    def commit_motion(self, sample, commit):
        """Serialize revocation with admission to the local SIM bridge."""
        with self._lock:
            lease = self.lease
            if (self._closed or (self.inbox is not None and self.inbox.failure) or
                    lease.retired or lease.velocity is None or
                    (lease.run_id, lease.generation, lease.mode) !=
                    (sample["run_id"], sample["generation"], sample["mode"]) or
                    lease.seq < sample["seq"] or not any(lease.velocity)):
                raise ValueError("REVOKED")
            # A later decision can shorten the window but cannot renew it.
            commit(time.monotonic_ns(), lease.seq, lease.expires, lease.velocity)
