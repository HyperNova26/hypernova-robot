# SPDX-License-Identifier: Apache-2.0
# Local HYPER v1 SIM. Eligibility is necessary, never a command or a lease.
uint8 VERSION=1
uint8 version
uint64 sim_time_ns
uint64 assessed_steady_ms
bool auto_eligible
bool teleop_eligible
bool stop_confirmed
bool held
bool estop_latched
# Display and event history only. Readers must not grant motion from text.
string reason
