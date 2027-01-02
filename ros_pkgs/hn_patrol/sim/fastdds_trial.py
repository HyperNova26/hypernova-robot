# SPDX-License-Identifier: Apache-2.0
"""Check the isolated Fast DDS environment before running the SIM probes."""
import re


MODES = {"sync": "SYNCHRONOUS", "async": "ASYNCHRONOUS"}
RMW = "rmw_fastrtps_cpp"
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
