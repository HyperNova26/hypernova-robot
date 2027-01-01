# SPDX-License-Identifier: Apache-2.0
"""SIM mission composition. Live trials and recovery use identical route policies."""
from functools import partial

from .corridor import CorridorPatrol, DrawnPatrol, strip_aligned
from .patrol_scan import detour


strip_patrol = partial(CorridorPatrol, alignment=strip_aligned)
drawn_patrol = partial(DrawnPatrol, plan_detour=detour)
