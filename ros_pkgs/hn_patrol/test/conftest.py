# SPDX-License-Identifier: Apache-2.0
"""Optional, read-only campus assets for the patrol tests."""
import os
from pathlib import Path

import pytest


@pytest.fixture
def nav2_v3():
    directory = Path(os.getenv("HN_DATA_DIR") or Path.home() / "hypernova-data") / "nav2_v3"
    if not directory.is_dir():
        pytest.skip("optional PAIR360 v3 data bundle is not installed")
    return directory
