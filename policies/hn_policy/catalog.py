# SPDX-License-Identifier: Apache-2.0
"""M21 SIM-only registration and raw, joint-side policy proposals.

Load before starting control. Neither model is qualified for hardware. Sensor
freshness, the LiDAR accumulator, motion grants and limits belong to the caller.
"""
from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
import hashlib
from io import BytesIO
from pathlib import Path
import sys
from threading import Lock
from types import ModuleType

import numpy as np
import yaml


class ContractError(ValueError):
    """A failed registration or observation cannot produce a new target."""


SOURCE = "44c6847207db06d232d8eee19bccab473123f815"
LOADER = "6511419bbe8a0e402a4be4966aaf35eda1c95c59987d5c5f3fb6ff722729e211"
RUNNER = "6b5ff1f7cbc96be79395bbd0936084f1faae89df39717ce82580b27a9050fc24"
_LOADING = Lock()


@dataclass(frozen=True)
class _Profile:
    hardware: str
    folder: str
    schema: int
    height: str
    spec_sha: str
    urdf_sha: str
    actor_sha: str


# A model may be exercised only on its declared robot. Each pinned YAML also
# fixes checkpoint file/hash, revision, frames, joint order, units, PD and scale.
_PROFILES = {
    3849: _Profile("proxy", "urdf_v0", 1, "height_hits_z",
                   "8fa026f507c40dcd1f2b42da68728a7b269b27fd9bfc4c87877e14befefdd2b9",
                   "7c3035e51c82f8b58ad048bc3f06f18741f89ac779c7a40309c0e92fbbfa13b0",
                   "eb03aa2f0e39c2a262635b891c52df23cb7cd056b6a092ed6daffeb176995b33"),
    4999: _Profile("v1", "urdf_v1", 2, "height_scan",
                   "4ee706f6b1eec2845fd7f94250b7b726e0be457d88a786c05b1fbf93ec05dfbb",
                   "4ccb21c80d3c1ca50e6e852d79ee5698ae4f24ed2c0bef006a622196199046e5",
                   "8a2f2cb2bc79ab009acc204e75d69c24b6ef9963d126e8b36ef42a1d3baa2e91"),
}


def _verified(path: Path, digest: str) -> bytes:
    try:
        data = path.read_bytes()
    except OSError as exc:
        raise ContractError(f"missing policy asset: {path.name}") from exc
    if hashlib.sha256(data).hexdigest() != digest:
        raise ContractError(f"policy asset mismatch: {path.name}")
    return data


def _runner(root, spec, actor):
    # The pinned script imports policy_io by its bare name. Bind it only during
    # startup and execute the verified bytes, never a caller's cached bytecode.
    directory = root / "policies/route_walk"
    loader_source = _verified(directory / "policy_io.py", LOADER)
    runner_source = _verified(directory / "runner.py", RUNNER)
    loader = ModuleType("policy_io")
    runner = ModuleType("_hn_policy_runner")
    with _LOADING:
        missing = object()
        previous = sys.modules.get("policy_io", missing)
        try:
            sys.modules["policy_io"] = loader
            exec(compile(loader_source, str(directory / "policy_io.py"), "exec"), loader.__dict__)
            exec(compile(runner_source, str(directory / "runner.py"), "exec"), runner.__dict__)
        finally:
            if previous is missing:
                del sys.modules["policy_io"]
            else:
                sys.modules["policy_io"] = previous
    return runner.PolicyRunner(loader.PolicyIO(spec), BytesIO(actor))


class Actor:
    """A single SIM session. Raw outputs are in radians, in named policy order."""

    def __init__(self, runner, profile, iteration):
        self._runner = runner
        io = runner.io
        self.iteration = iteration
        self.hardware_revision = profile.hardware
        self.height_source = profile.height
        self.joints = io.joints
        self.kp, self.kd = io.kp, io.kd
        self._sizes = {term.source: term.dim for term in io.obs_terms if term.source != "last_action"}
        self._sizes["base_pos_z"] = 1
        self.provenance = dict(
            source_commit=SOURCE, hardware_revision=self.hardware_revision, iteration=iteration,
            policy=io.raw["policy"]["name"], schema_version=io.schema, height_source=self.height_source,
            policy_dt_s=io.policy_dt, policy_io_sha256=profile.spec_sha, urdf_sha256=profile.urdf_sha,
            checkpoint_sha256=io.raw["policy"]["checkpoint"]["sha256"], actor_sha256=profile.actor_sha,
            loader_sha256=LOADER, runner_sha256=RUNNER,
            adapter_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
            hardware_approved=False, policy_approved=False)
        self.reset()

    @property
    def default_pos(self):
        return self._runner.io.default_pos.copy()

    @property
    def last_action(self):
        return self._runner.last_action.copy()

    def reset(self):
        self._runner.reset()
        self._failed = False

    def act(self, state: Mapping) -> np.ndarray:
        """Do not let clipping hide a failed sensor. An error requires reset."""
        if self._failed:
            raise ContractError("policy reset required")
        self._failed = True
        if not isinstance(state, Mapping) or set(state) != self._sizes.keys():
            raise ContractError("observation sources do not match policy")
        values = {}
        try:
            with np.errstate(over="raise", invalid="raise"):
                for key, size in self._sizes.items():
                    value = np.asarray(state[key])
                    if key == "base_pos_z" and not value.ndim:
                        value = value.reshape(1)
                    if value.shape != (size,) or value.dtype.kind not in "iuf" or not np.isfinite(value).all():
                        raise ContractError(f"invalid observation: {key}")
                    values[key] = value
                targets = self._runner.act(values)
        except ContractError:
            raise
        except (TypeError, ValueError, ArithmeticError) as exc:
            raise ContractError("invalid policy inference") from exc
        if targets.shape != (12,) or not np.isfinite(targets).all():
            raise ContractError("invalid joint targets")
        self._failed = False
        return targets


def load_actor(root, actor_npz, *, iteration=4999, hardware_revision="v1") -> Actor:
    """Bind an exported NPZ to the exact SIM contract and checked-in source."""
    if type(iteration) is not int or iteration not in _PROFILES:
        raise ContractError("unknown policy")
    profile = _PROFILES[iteration]
    if type(hardware_revision) is not str or hardware_revision != profile.hardware:
        raise ContractError("policy/robot mismatch")
    root = Path(root)
    folder = root / "policies" / profile.folder
    spec = yaml.safe_load(_verified(folder / "policy_io.yaml", profile.spec_sha))
    checkpoint = spec["policy"]["checkpoint"]
    if (spec["schema_version"] != profile.schema or spec["robot"]["hardware_revision"] != hardware_revision
            or checkpoint["iteration"] != iteration or spec["rate"]["policy_dt_s"] != .02
            or spec["observations"]["terms"][-1]["source"] != profile.height):
        raise ContractError("inconsistent policy contract")
    _verified(root / spec["robot"]["urdf"], profile.urdf_sha)
    _verified(folder / "pretrained" / checkpoint["file"], checkpoint["sha256"])
    actor = _verified(Path(actor_npz), profile.actor_sha)
    return Actor(_runner(root, spec, actor), profile, iteration)
