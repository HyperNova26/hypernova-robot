# SPDX-License-Identifier: Apache-2.0
"""M32 build admission with tiny files. No ROS, physical devices or campus assets."""
import json
from types import SimpleNamespace

import pytest

import m32_bundle as m


@pytest.fixture
def rig(tmp_path, monkeypatch):
    root = tmp_path/"archive"
    repo = tmp_path/"repo"
    build = tmp_path/"fw"
    trial = tmp_path/"trial"
    trial.mkdir()
    for base, paths in ((root, (m.NAV, "ros_pkgs/hn_interfaces/msg/state.msg")),
                        (repo, ("policy.py",)),
                        (build, (*m.GO, "hn_sim_limits.h", "native/loop_bridge", "sanitized/loop_bridge"))):
        for rel in paths:
            path = base/rel
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(rel)
    monkeypatch.setattr(m, "ROOT", repo)
    monkeypatch.setattr(m, "SOURCES", ("policy.py",))
    monkeypatch.setattr(m, "REFERENCE", m.digest(m.files(root, m.EXTRACT)))
    monkeypatch.setattr(m, "MOTOR", m.digest(m.files(build, m.GO)))
    for k, v in m.DDS.items():
        monkeypatch.setenv(k, v)
    (root/"m32-inputs.json").write_text(json.dumps(m.inputs(root)))
    (root/"m32-build.json").write_text(json.dumps(m.bundle(root, build)))
    return SimpleNamespace(root=root, repo=repo, build=build, trial=trial, nav=root/m.NAV,
                           native=build/"native/loop_bridge", replay=build/"sanitized/loop_bridge")


@pytest.mark.parametrize("base,name", [("repo", "policy.py"), ("root", m.NAV),
                                      ("root", "ros_pkgs/hn_interfaces/msg/state.msg"),
                                      ("build", "hn_sim_limits.h"), ("build", m.GO[0]),
                                      ("build", "native/loop_bridge"), ("build", "sanitized/loop_bridge")])
def test_mixed_build_rejected(rig, base, name):
    (getattr(rig, base)/name).write_text("different")
    with pytest.raises(ValueError, match="M32_"):
        m.admit(rig.root, rig.nav, rig.native, rig.trial)
    assert not (rig.trial/"bundle.json").exists()


def test_replay_requires_matching_build_and_instrumented_bridge(rig):
    m.admit(rig.root, rig.nav, rig.native, rig.trial)
    m.replay_bundle(rig.root, rig.replay, rig.trial)
    with pytest.raises(ValueError, match="M32_REPLAY"):
        m.replay_bundle(rig.root, rig.native, rig.trial)
    rig.native.write_text("changed after run")
    with pytest.raises(ValueError, match="M32_REPLAY"):
        m.replay_bundle(rig.root, rig.replay, rig.trial)


@pytest.mark.parametrize("key", m.DDS)
def test_unapproved_transport_rejected(rig, key, monkeypatch):
    monkeypatch.delenv(key)
    with pytest.raises(ValueError, match="M32_SIM_CONFIGURATION"):
        m.admit(rig.root, rig.nav, rig.native, rig.trial)
