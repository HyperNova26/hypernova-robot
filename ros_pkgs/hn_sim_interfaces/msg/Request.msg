# SPDX-License-Identifier: Apache-2.0
# Simulation only. All host timestamps use the same Linux monotonic clock.
uint8 APP=1
uint8 PERMIT=2
uint8 ACQUIRE_AUTO=3
uint8 ACQUIRE_TELEOP=4
uint8 NAV=5
uint8 TELEOP=6
uint8 STOP=7

uint32 run_id
uint32 generation
uint32 seq
uint64 issued_ms
uint8 kind
bool deadman
geometry_msgs/Twist twist
