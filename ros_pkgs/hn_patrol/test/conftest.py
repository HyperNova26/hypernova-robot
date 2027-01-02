# SPDX-License-Identifier: Apache-2.0
"""Optional, read-only campus assets for the patrol tests."""
import os
import sys
from pathlib import Path

import pytest

# Keep simulator modules out of the installed ROS package.
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'sim'))


@pytest.fixture
def nav2_v3():
    directory = Path(os.getenv("HN_DATA_DIR") or Path.home() / "hypernova-data") / "nav2_v3"
    if not directory.is_dir():
        pytest.skip("optional PAIR360 v3 data bundle is not installed")
    return directory
