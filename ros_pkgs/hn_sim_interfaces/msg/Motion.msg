# SPDX-License-Identifier: Apache-2.0
# A single decision, valid strictly before expires_ms. Inactive => zero velocity.
uint8 NONE=0
uint8 AUTO=1
uint8 TELEOP=2

uint32 run_id
uint32 generation
uint32 seq
uint64 issued_ms
uint64 expires_ms
uint8 mode
bool active
geometry_msgs/Twist twist
string reason
