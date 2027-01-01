# SPDX-License-Identifier: Apache-2.0
"""Archived SIM evidence can be checked offline without invoking its binaries."""
import json

import pytest

from . import manifest
from .records import equal, loads


@pytest.fixture
def report(tmp_path):
    (tmp_path/"case").mkdir()
    (tmp_path/"case/data").write_bytes(b"observations")
    files = manifest.index(tmp_path, ("case/*",))
    (tmp_path/"evidence.json").write_text(json.dumps(files))
    summary = dict(checks_passed=True, simulation_only=True, hardware_approved=False, acceptance="HELD",
                   evidence_sha256=manifest.sha(tmp_path/"evidence.json"))
    (tmp_path/"summary.json").write_text(json.dumps(summary))
    return tmp_path, manifest.sha(tmp_path/"summary.json")


@pytest.mark.parametrize("file", ["case/data", "evidence.json", "summary.json"])
def test_edited_reports_rejected(report, file):
    path, digest = report
    assert manifest.verify(path, digest) == 1
    (path/file).write_bytes(b"changed")
    with pytest.raises(ValueError):
        manifest.verify(path, digest)


def test_missing_or_indirect_evidence(report):
    path, digest = report
    (path/"case").rename(path/"other")
    with pytest.raises(ValueError):
        manifest.verify(path, digest)
    (path/"case").symlink_to(path/"other", target_is_directory=True)
    with pytest.raises(ValueError):
        manifest.verify(path, digest)


@pytest.mark.parametrize("text", ['{"valid":true,"valid":false}', '[NaN]', '[-Infinity]', '[1e999]'])
def test_ambiguous_records_rejected(text):
    with pytest.raises(ValueError):
        loads(text)
    assert not equal({"count": False}, {"count": 0})
