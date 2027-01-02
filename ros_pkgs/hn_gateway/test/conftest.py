# SPDX-License-Identifier: Apache-2.0
"""Make the source-only SIM scenarios available to gateway regression tests."""
from pathlib import Path
import sys


PACKAGES = Path(__file__).resolve().parents[2]
for package in ("hn_gateway", "hn_patrol"):
    source = PACKAGES / package
    sys.path[:0] = [str(source), str(source / "sim")]
