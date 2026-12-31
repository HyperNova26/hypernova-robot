# SPDX-License-Identifier: Apache-2.0
"""Check all M17 slab hulls after compilation against the pinned URDF collision surfaces."""
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from refine_geometry import GEOMETRY, read_faces


TOL_M = 1e-7  # Same material-coordinate tolerance as the M14 float32 mesh check.


def witnesses(faces, low, high):
    """Independently enumerate vertices and intersections on each closed z interval."""
    points = faces.reshape(-1, 3)
    parts = [points[(points[:, 2] >= low) & (points[:, 2] <= high)]]
    for a, b in ((0, 1), (1, 2), (2, 0)):
        start, end = faces[:, a], faces[:, b]
        for plane in (low, high):
            if not np.isfinite(plane):
                continue
            i = (start[:, 2]-plane) * (end[:, 2]-plane) < 0
            before, after = start[i], end[i]
            t = ((plane-before[:, 2])/(after[:, 2]-before[:, 2]))[:, None]
            parts.append((1.-t)*before + t*after)
    return np.unique(np.vstack(parts), axis=0)


def exterior_error(vertices, points):
    """Maximum excess over a compiled hull's supporting planes, in metres."""
    from scipy.spatial import ConvexHull

    if not len(points) or not np.isfinite(points).all():
        raise ValueError("missing coverage witnesses")
    planes = ConvexHull(vertices).equations
    error = float((points @ planes[:, :3].T + planes[:, 3]).max())
    if not np.isfinite(error) or error > TOL_M:
        raise ValueError(f"uncovered collision surface ({error} m)")
    return max(0., error)


def verify(urdf, old, new):
    from scipy.spatial.transform import Rotation

    fields = ("body_mass", "body_inertia", "body_ipos", "body_iquat", "body_parentid",
              "jnt_pos", "jnt_axis", "jnt_range", "jnt_limited", "dof_damping", "dof_armature",
              "dof_frictionloss", "actuator_ctrlrange", "actuator_trnid", "exclude_signature")
    for key in fields:
        if not np.array_equal(getattr(old, key), getattr(new, key)):
            raise ValueError("changed plant field " + key)
    if new.ngeom != old.ngeom + 25 or new.npair or new.opt.disableflags != old.opt.disableflags:
        raise ValueError("unexpected collision model")
    names = ["base_trunk_c05", *(f"{leg}_thigh_thigh_c03" for leg in ("FL", "FR", "RL", "RR"))]
    xml = ET.parse(urdf)
    rows = []
    for name in names:
        base = old.geom("hn_" + name).id
        link = old.body(old.geom_bodyid[base]).name.removeprefix("hn_")
        part = xml.find(f"./link[@name='{link}']/collision[@name='{name}']")
        mesh, origin = part.find("geometry/mesh"), part.find("origin")
        filename = Path(mesh.attrib["filename"])
        source = read_faces(urdf.parent / filename)
        cuts = GEOMETRY[filename.stem.removesuffix("_mirror")]
        scale = np.array(mesh.attrib["scale"].split(), float)
        xyz = np.array(origin.attrib["xyz"].split(), float)
        rot = Rotation.from_euler("xyz", np.array(origin.attrib["rpy"].split(), float)).as_matrix()
        for i, (low, high) in enumerate(zip([-np.inf, *cuts], [*cuts, np.inf])):
            geom = new.geom(f"hn_{name}_slab{i}").id
            for key in ("bodyid", "type", "group", "contype", "conaffinity", "condim", "priority",
                        "friction", "margin", "gap", "solref", "solimp", "solmix"):
                field = "geom_" + key
                if not np.array_equal(getattr(old, field)[base], getattr(new, field)[geom]):
                    raise ValueError("changed collision field " + key)
            if not new.geom_contype[geom] or not new.geom_conaffinity[geom]:
                raise ValueError("disabled collision")
            mid = new.geom_dataid[geom]
            first, count = new.mesh_faceadr[mid], new.mesh_facenum[mid]
            # Generated uservert meshes have compiler-generated convex faces.
            indices = np.unique(new.mesh_face[first:first+count])
            vertices = new.mesh_vert[new.mesh_vertadr[mid] + indices].astype(float)
            rotation = Rotation.from_quat(np.roll(new.geom_quat[geom], -1)).as_matrix()
            local = vertices @ rotation.T + new.geom_pos[geom]
            points = (witnesses(source, low, high)*scale) @ rot.T + xyz
            excess = exterior_error(local, points)
            rows.append(dict(geom=new.geom(geom).name, points=len(points), excess_m=excess))
    return dict(slabs=rows, max_excess_m=max(row["excess_m"] for row in rows), tolerance_m=TOL_M,
                checked_fields=list(fields), original_geoms=old.ngeom, refined_geoms=new.ngeom)
