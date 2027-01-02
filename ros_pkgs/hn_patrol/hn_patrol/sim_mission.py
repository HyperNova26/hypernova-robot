# SPDX-License-Identifier: Apache-2.0
"""SIM mission composition. Live trials and recovery use identical route policies."""
from functools import partial

from .corridor import CorridorPatrol
from .corridor_geometry import strip_aligned
from .recovery import RecoveryPatrol


# Fixed SIM survey near the dock. A route outside coverage remains on hold.
ANCHORS = {"A": (-49.5, 118.6), "B": (-47., 118.6), "C": (-48.2, 121.)}
strip_patrol = partial(CorridorPatrol, alignment=strip_aligned)
drawn_patrol = partial(RecoveryPatrol, anchors=ANCHORS)
