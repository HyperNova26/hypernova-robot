# SPDX-License-Identifier: Apache-2.0
"""Make the same tool modules available in pytest and in the executable scripts."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
