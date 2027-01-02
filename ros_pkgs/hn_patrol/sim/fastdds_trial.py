# SPDX-License-Identifier: Apache-2.0
"""M18 Fast DDS SIM. Read the middleware and endpoint evidence before arming."""
import os
from pathlib import Path
import re


MODES = {"sync": "SYNCHRONOUS", "async": "ASYNCHRONOUS"}
RMW = "rmw_fastrtps_cpp"
TOPICS = {"/cmd_vel": "hn_motion_guard", "/sim/m5/decision": "hn_motion_guard",
          "/sim/guard/robot_state": "guard_monitor", "/sim/guard/diagnostics": "guard_monitor",
          "/sim/guard/assessment": "guard_monitor", "/sim/m5/request": "hn_patrol"}
PROCESSES = {"host", "guard_monitor", "guard_nav", "filter_mask_server", "sim_nogo_server",
             "map_server", "costmap_filter_info_server", "planner_server", "controller_server",
             "behavior_server", "lifecycle_manager"}
OVERRIDES = ("ROS_STATIC_PEERS", "ROS_LOCALHOST_ONLY", "ROS_DISCOVERY_SERVER", "FASTDDS_BUILTIN_TRANSPORTS",
             "FASTDDS_DEFAULT_PROFILES_FILE", "FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_ENVIRONMENT_FILE",
             "ROS_SUPER_CLIENT", "FASTDDS_STATISTICS")


def check_environment(mode, env):
    expected = dict(RMW_IMPLEMENTATION=RMW, ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
                    RMW_FASTRTPS_PUBLICATION_MODE=MODES[mode], RMW_FASTRTPS_USE_QOS_FROM_XML="0",
                    SKIP_DEFAULT_XML="1")
    if (any(env.get(k) != v for k, v in expected.items()) or any(env.get(k) for k in OVERRIDES)
            or not re.fullmatch("[1-9][0-9]?", env.get("ROS_DOMAIN_ID", ""))):
        raise ValueError("expected isolated M18 Fast DDS environment")
    return expected


def capture(mode, world):
    from rclpy.utilities import get_rmw_implementation_identifier

    env = check_environment(mode, os.environ)
    rmw = get_rmw_implementation_identifier()
    if rmw != RMW:
        raise RuntimeError("the active RMW is not Fast DDS")
    topics = {}
    for topic, owner in TOPICS.items():
        writers = world.node.get_publishers_info_by_topic(topic)
        if len(writers) != 1 or writers[0].node_name != owner or writers[0].node_namespace != "/":
            raise RuntimeError(f"unexpected writer on {topic}")
        qos = writers[0].qos_profile
        if qos.reliability.name != "RELIABLE" or qos.durability.name != "VOLATILE":
            raise RuntimeError(f"unexpected writer QoS on {topic}")
        topics[topic] = dict(owner=owner, reliability=qos.reliability.name, durability=qos.durability.name)
    # Inspect only this run's direct children and self. No arbitrary PID input.
    pids = dict(host=os.getpid(), **{k: p.pid for k, p in world.procs.items()})
    if pids.keys() != PROCESSES:
        raise RuntimeError("incomplete campus SIM graph")
    libraries = {}
    for key, pid in pids.items():
        names = {line.split("/")[-1] for line in Path(f"/proc/{pid}/maps").read_text().splitlines()}
        libs = sorted(n for n in names if n.startswith(("libfastrtps.so", "librmw_fastrtps_cpp.so")))
        if (len(libs) != 2 or not libs[0].startswith("libfastrtps.so.") or
                libs[1] != "librmw_fastrtps_cpp.so" or libraries and libs != libraries["host"]):
            raise RuntimeError(f"missing Fast DDS runtime in {key}")
        libraries[key] = libs
    return dict(mode=mode, domain=int(os.environ["ROS_DOMAIN_ID"]), environment=env, rmw=rmw,
                publishers=topics, libraries=libraries, affinity=sorted(os.sched_getaffinity(0)))
