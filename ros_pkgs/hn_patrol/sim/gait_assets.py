# SPDX-License-Identifier: Apache-2.0
"""Offline M10 preflight. CampusInputs.prepare checks the matching 2D layers."""
import hashlib
import json
from pathlib import Path


SOURCE = "44c6847207db06d232d8eee19bccab473123f815"
ROBOT = "description/hn_v1_hyper"
URDF = f"{ROBOT}/hypernova_hyper.urdf"
MESHES = f"{ROBOT}/mesh_manifest.json"
CHECKSUMS = "sim_scenes/pair360_map_v3/checksums.json"
TERRAIN = Path("pair360_map_v3/src/PAIR360-Go2-mesh_v3")
SCENE = TERRAIN / "scene/scene.xml"
SCENE_FILES = ("scene/scene.xml", "scene/hfields/pair360_ground_000.bin",
               "scene/hfields/pair360_nogo_000.bin")

# Same actor, URDF, policy and runner as M5 physics_replay. Keep preflight
# independent of its MuJoCo imports and of untrusted code in the working tree.
PINNED = {
    "actor.npz": "8a2f2cb2bc79ab009acc204e75d69c24b6ef9963d126e8b36ef42a1d3baa2e91",
    URDF: "4ccb21c80d3c1ca50e6e852d79ee5698ae4f24ed2c0bef006a622196199046e5",
    MESHES: "0d5a912daf7d8e94e996c2b5c692a209422faf46dcc09148d79a7ae315c0c67f",
    CHECKSUMS: "a8d9750c82e0d5719fe82a03a56b6bb70ae05d5ca019f68813e32948a9c0669e",
    "policies/urdf_v1/policy_io.yaml": "4ee706f6b1eec2845fd7f94250b7b726e0be457d88a786c05b1fbf93ec05dfbb",
    "policies/urdf_v1/pretrained/hn_hyperv1_rough_lidar_model_4999.pt":
        "99fd3de8835d0b8fb3d5fceaaec9e6d327abdb6e56e87ab9cc8f9a1b7cb58389",
    "policies/route_walk/play_mujoco.py": "5b52ad71ff2239f33e9d036592bb2e0d96cbba3d966313d9938fb7cc89085c1b",
    "policies/route_walk/export_actor.py": "16eff1ed83abed1525c1d680173ced336d5fceea863597f67071f16276af822c",
    "policies/route_walk/runner.py": "6b5ff1f7cbc96be79395bbd0936084f1faae89df39717ce82580b27a9050fc24",
    "policies/route_walk/policy_io.py": "6511419bbe8a0e402a4be4966aaf35eda1c95c59987d5c5f3fb6ff722729e211",
    "policies/route_walk/actuator_model.py": "69edc13c66a2f51250ba5f1fac81f4c22e7eb50add78ad308e432341ddfa1bae",
    "policies/route_walk/lidar_memory.py": "322532825e137ae8d9ebe863c6455e398ef9f0bb318853d7827924e61207628a",
    "policies/route_walk/nav_lidar.py": "7a90a23f6888de113c44643a38e9107dac9d3b98292b3de81f5309bea03fbab4",
    "policies/route_walk/route_nav.py": "ad6fd828e4da1b131fa2ef0162c04911af3fae382c3bc13ec50b9f577af4109f",
    "policies/route_walk/sim_nav.py": "0c8726b82dd04474e71807a32af2ea3ab24063f0e5526933fc7a886c57d9fa80",
    "policies/route_walk/sim_ros.py": "2281125e625d71ad95a862f86ff31b14c1665f70a63735750662f90dc5675a28",
}


def validate_assets(root: Path, data: Path) -> dict:
    """Verify extracted inputs before importing the runner or loading the scene."""
    hashes, manifests = {}, {}

    def check(base, name, expected, size=None):
        path = base / name
        try:
            with path.open("rb") as stream:
                if name in (MESHES, CHECKSUMS):
                    raw = stream.read()
                    digest = hashlib.sha256(raw).hexdigest()
                else:
                    digest = hashlib.file_digest(stream, "sha256").hexdigest()
                if digest != expected or (size is not None and path.stat().st_size != size):
                    raise ValueError(f"GAIT_ASSET_MISMATCH: {name}")
                if name in (MESHES, CHECKSUMS):
                    manifests[name] = json.loads(raw)
                hashes[name] = digest
        except OSError as exc:
            raise ValueError(f"GAIT_ASSET_UNAVAILABLE: {name}") from exc

    for name, digest in PINNED.items():
        check(root, name, digest)
    meshes = manifests[MESHES]["assets"]
    for name, digest in meshes.items():
        check(root, f"{ROBOT}/meshes/{name}", digest)
    for name in SCENE_FILES:
        metadata = manifests[CHECKSUMS]["source_files"][name]
        check(data, str(TERRAIN / name), metadata["sha256"], metadata["bytes"])
    return dict(source_commit=SOURCE, actor_sha256=hashes["actor.npz"], urdf_sha256=hashes[URDF],
                scene_sha256=hashes[str(SCENE)], mesh_count=len(meshes), sha256=hashes)
