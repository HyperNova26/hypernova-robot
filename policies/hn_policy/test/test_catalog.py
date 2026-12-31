# SPDX-License-Identifier: Apache-2.0
"""Offline registration and inference against both pinned, same-shape actors."""
from io import BytesIO
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile

import numpy as np
import pytest

from hn_policy.catalog import ContractError, SOURCE, load_actor


@pytest.fixture(scope="module")
def assets(tmp_path_factory):
    if os.getenv("HN_M21_ASSETS"):
        return Path(os.environ["HN_M21_ASSETS"])
    root = tmp_path_factory.mktemp("policy-assets")
    archive = subprocess.check_output(
        ["git", "archive", SOURCE, "policies/route_walk", "policies/urdf_v0", "policies/urdf_v1",
         "description/hn_v0_go2/hypernova_go2.urdf", "description/hn_v1_hyper/hypernova_hyper.urdf"],
        cwd=Path(__file__).resolve().parents[3])
    with tarfile.open(fileobj=BytesIO(archive)) as files:
        files.extractall(root, filter="data")
    for version, iteration in enumerate((3849, 4999)):
        model = root / f"policies/urdf_v{version}"
        checkpoint, = (model / "pretrained").glob("*.pt")
        subprocess.run([os.getenv("HN_ACTOR_PYTHON", sys.executable), "-B",
                        root / "policies/route_walk/export_actor.py", model / "policy_io.yaml",
                        checkpoint, root / f"actor-{iteration}.npz"], check=True)
    return root


def observation(actor):
    return dict(base_lin_vel_b=np.zeros(3), base_ang_vel_b=np.zeros(3), projected_gravity_b=[0, 0, -1],
                command=[.3, 0, 0], joint_pos=actor.default_pos, joint_vel=np.zeros(12), base_pos_z=.32,
                **{actor.height_source: np.zeros(187)})


@pytest.mark.parametrize("iteration,revision,height", [(3849, "proxy", "height_hits_z"), (4999, "v1", "height_scan")])
def test_identical_dimensions_require_the_right_robot_and_weights(assets, iteration, revision, height):
    path = assets / f"actor-{iteration}.npz"
    actor = load_actor(assets, path, iteration=iteration, hardware_revision=revision)
    assert (actor.iteration, actor.hardware_revision, actor.height_source) == (iteration, revision, height)
    assert actor.joints == tuple(f"{leg}_{joint}_joint" for joint in ("hip", "thigh", "calf")
                                 for leg in ("FL", "FR", "RL", "RR"))
    assert (actor.kp, actor.kd) == (25., .5)
    assert not json.loads(json.dumps(actor.provenance))["hardware_approved"]
    state = observation(actor)
    first = actor.act(state)
    assert first.dtype == np.float32 and first.shape == (12,)
    np.testing.assert_array_equal(first, actor.default_pos + .25 * actor.last_action)
    assert not np.array_equal(first, actor.act(state))
    actor.reset()
    assert not actor.last_action.any()
    np.testing.assert_array_equal(first, actor.act(state))
    other, other_revision = (3849, "proxy") if iteration == 4999 else (4999, "v1")
    with pytest.raises(ContractError, match="robot"):
        load_actor(assets, path, iteration=iteration, hardware_revision=other_revision)
    with pytest.raises(ContractError, match="asset mismatch"):
        load_actor(assets, path, iteration=other, hardware_revision=other_revision)
    with pytest.raises(ContractError, match="sources"):
        state["height_scan" if height == "height_hits_z" else "height_hits_z"] = state.pop(height)
        actor.act(state)


PINNED_ASSETS = (
    "policies/urdf_v1/policy_io.yaml", "description/hn_v1_hyper/hypernova_hyper.urdf",
    "policies/urdf_v1/pretrained/hn_hyperv1_rough_lidar_model_4999.pt",
    "policies/route_walk/policy_io.py", "policies/route_walk/runner.py", "actor-4999.npz",
)


@pytest.mark.parametrize("name", PINNED_ASSETS)
def test_fails_closed_on_substituted_assets(assets, tmp_path, name):
    for item in PINNED_ASSETS:
        path = tmp_path / item
        path.parent.mkdir(parents=True, exist_ok=True)
        if name == item:
            path.write_bytes((assets / item).read_bytes() + b"\n")
        else:
            path.symlink_to((assets / item).resolve())
    with pytest.raises(ContractError, match="asset mismatch"):
        load_actor(tmp_path, tmp_path / "actor-4999.npz")


def test_ambient_loader_does_not_override_verified_code(assets, monkeypatch):
    existing = object()
    monkeypatch.setitem(sys.modules, "policy_io", existing)
    load_actor(assets, assets / "actor-4999.npz")
    assert sys.modules["policy_io"] is existing


@pytest.mark.parametrize("key,value", [
    ("height_scan", np.full(187, np.inf)), ("joint_pos", np.full(12, np.nan)),
    ("base_pos_z", [1, 2]), ("command", [[0., 0., 0.]]), ("command", [True] * 3),
    ("command", [0., 1.e100, 0.]), ("joint_vel", [0.] * 11),
    ("last_action", np.zeros(12)), ("height_hits_z", np.zeros(187)),
])
def test_bad_observations_cannot_reuse_history(assets, key, value):
    actor = load_actor(assets, assets / "actor-4999.npz")
    state = observation(actor)
    initial = actor.act(state)
    with pytest.raises(ContractError):
        actor.act({**state, key: value})
    with pytest.raises(ContractError, match="reset"):
        actor.act(state)
    actor.reset()
    np.testing.assert_array_equal(actor.act(state), initial)


def test_unregistered_policy_has_no_fallback(assets):
    for iteration in (4999., True, "4999", 0):
        with pytest.raises(ContractError, match="unknown policy"):
            load_actor(assets, assets / "actor-4999.npz", iteration=iteration)
    with pytest.raises(ContractError, match="missing policy asset"):
        load_actor(assets, assets / "absent.npz")
