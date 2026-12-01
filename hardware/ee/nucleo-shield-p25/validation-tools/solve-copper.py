# SPDX-License-Identifier: CERN-OHL-S-2.0
"""Solve DC sheet/barrel resistances from export-copper.py and report paired-pin losses."""
import argparse
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components, laplacian
from scipy.sparse.linalg import splu


RHO_85C = 1.724e-8 * (1 + .00393 * 65)
BARREL_PLATING = 20e-6
LAYER_DEPTH_MM = (0, .22, 1.38, 1.6)  # conservative plated length across the 1.60 mm board


def loads(rail):
    """Positive GND values are true return injection. Positive rail values represent droop."""
    if rail == "GND":
        ground = {
            "J17.2": -1.238435, "J23.4": .509179, "J23.6": -.230, "J23.8": -.230,
            "J24.2": .709256 - .391, "U6.4": .011, "U16.12": .020,
            **{f"J{p}.2": .095 for p in range(19, 23)}, "U17.4": .020, "J14.2": .061,
            **{f"J{p}.2": .040 for p in range(7, 11)}, "J11.3": .005, "J11.13": .005,
            "J13.2": .0011, "Q1.1": .020, "U1.7": .010,
            "J1.8": .380 - (.001 + .160 + .010 + .0011 + .020 + .010),
        }
        return ground
    if rail == "+3V3_RS485":
        return {"J23.5": -.230, "J23.7": -.230, **{f"J{p}.1": .095 for p in range(19, 23)},
                "J14.6": .060, "U17.7": .020}
    if rail == "+3V3":
        return {"J1.16": -.2031, **{f"J{p}.1": .040 for p in range(7, 11)},
                "J11.1": .005, "J11.2": .005, "J14.1": .001, "J13.1": .0011,
                "J16.1": .020, "U1.14": .011}
    if rail == "J17_PROTECTED":
        return {"R68.2": -1.22, "J24.1": .71, "R74.1": .510}
    ends = {
        "EXT_5V_IN": ("J17.1", "F1.2", 1.24), "EXT_5V_FUSED": ("F1.1", "R75.1", 1.24),
        "J17_DAMPED": ("R75.2", "Q3.2", 1.24), "SURGE_SOURCE": ("Q3.3", "Q4.3", 1.24),
        "J17_ISENSE": ("Q4.2", "R68.1", 1.24), "RS_BUCK_VIN": ("R74.2", "J23.3", .510),
        "BOOST_6V": ("J24.3", "U6.5", .391), "E5V_REG": ("U6.3", "U14.1", .380),
        "E5V_PROTECTED": ("U14.6", "J1.6", .380),
    }
    source, load, current = ends[rail]
    return {source: -current, load: current}


def plane_edges(mask, block, layer, sheet_r):
    ny, nx = np.array(mask.shape) // block
    m = mask[:ny * block, :nx * block]
    ids = np.arange(nx * ny).reshape(ny, nx) + layer * nx * ny
    density = m.reshape(ny, block, nx, block).mean(axis=(1, 3))
    # Use the fraction conducting on the shared cell face and in each cell.
    wx = (m[:, block-1:-block:block] & m[:, block::block]).reshape(ny, block, nx-1).mean(axis=1)
    wy = (m[block-1:-block:block] & m[block::block]).reshape(ny-1, nx, block).mean(axis=2)
    horizontal = np.minimum(np.minimum(density[:, :-1], density[:, 1:]), wx)
    vertical = np.minimum(np.minimum(density[:-1], density[1:]), wy)
    for a, b, area in [(ids[:, :-1], ids[:, 1:], horizontal), (ids[:-1], ids[1:], vertical)]:
        active = area > 0
        yield a[active], b[active], area[active] / sheet_r


def solve(folder, block, copper_um, *, factor=splu):
    rows, cols, conductance = [], [], []
    contacts = json.loads((folder / "contacts.json").read_text(encoding="utf-8"))
    for layer, thickness in enumerate(copper_um):
        with Image.open(folder / f"{layer}.png") as image:
            mask = np.array(image, dtype=bool)
        ny, nx = np.array(mask.shape) // block
        for left, right, weights in plane_edges(mask, block, layer, RHO_85C / (thickness * 1e-6)):
            rows.append(left)
            cols.append(right)
            conductance.append(weights)
    ncells = nx * ny
    pins = {}
    for item in contacts:
        x, y = item["xy"]
        base = (y // block) * nx + x // block
        layers = item["layers"]
        if item["pin"]:
            pins[item["pin"]] = base + layers[0] * ncells
        if item["drill"] > 0:
            for i, j in zip(layers, layers[1:]):
                length_m = (LAYER_DEPTH_MM[j] - LAYER_DEPTH_MM[i]) * 1e-3
                area_m2 = math.pi * item["drill"] * 1e-3 * BARREL_PLATING
                rows.append([base + i * ncells])
                cols.append([base + j * ncells])
                conductance.append([area_m2 / (length_m * RHO_85C)])
    a, b, g = np.hstack(rows), np.hstack(cols), np.hstack(conductance)
    adjacency = csr_matrix((np.r_[g, g], (np.r_[a, b], np.r_[b, a])), shape=(4*ncells, 4*ncells))
    _, groups = connected_components(adjacency)
    currents = loads(folder.name)
    if abs(sum(currents.values())) > 1e-7:
        raise ValueError(f"Unbalanced current on {folder.name}")
    ref = pins[next(iter(currents))]
    keep = groups == groups[ref]
    keep[ref] = False
    index = np.cumsum(keep) - 1
    rhs = np.zeros(keep.sum())
    for pin, current in currents.items():
        node = pins[pin]
        if node != ref:
            if not keep[node]:
                raise RuntimeError(f"Under-resolved or open {folder.name} pad {pin}")
            rhs[index[node]] += current
    matrix = laplacian(adjacency).tocsr()[keep][:, keep].tocsc()
    voltage = factor(matrix, permc_spec="MMD_AT_PLUS_A").solve(rhs)
    residual_a = np.max(np.abs(matrix @ voltage - rhs))
    if residual_a > 1e-7:
        raise ValueError(f"{folder.name} nodal current residual {residual_a} A")
    return {pin: (float(voltage[index[node]] * 1000) if node != ref else 0)
            for pin, node in pins.items() if node == ref or keep[node]}


def metrics(potentials):
    def drop(net, source, dest):
        return potentials[net][dest] - potentials[net][source]

    g = potentials["GND"]
    rs = potentials["+3V3_RS485"]
    trunk = sum(drop(name, *ends) for name, ends in {
        "EXT_5V_IN": ("J17.1", "F1.2"), "EXT_5V_FUSED": ("F1.1", "R75.1"),
        "J17_DAMPED": ("R75.2", "Q3.2"), "SURGE_SOURCE": ("Q3.3", "Q4.3"),
        "J17_ISENSE": ("Q4.2", "R68.1")}.items())
    result = {
        "J17.1 to R68.1 positive": trunk,
        "J17 to J24 input with return": trunk + drop("J17_PROTECTED", "R68.2", "J24.1") + g["J24.2"]-g["J17.2"],
        "R68 to J23 input with additional return": drop("J17_PROTECTED","R68.2","R74.1")
            + drop("RS_BUCK_VIN","R74.2","J23.3") + g["J23.4"]-g["J24.2"],
        "J24 output to U6 input with return": drop("BOOST_6V","J24.3","U6.5") + g["U6.4"]-g["J24.2"],
        "U6 output to CN7-6 with return": drop("E5V_REG","U6.3","U14.1")
            + drop("E5V_PROTECTED","U14.6","J1.6") + g["J1.8"]-g["U6.4"],
    }

    def senses(positive, ground):
        # dK, d77 are positive-rail droops. Ground offsets are physical rises.
        dK, d77 = rs["D17.2"]-rs[positive], rs["R77.1"]-rs[positive]
        u13 = dK + (1+1050/2490)*(g["U13.4"]-g[ground]) - (1050/2490)*(g["R64.2"]-g[ground])
        u17 = (1+1000/3400)*dK - (1000/3400)*d77 + g["R78.2"]-g[ground]
        return u13, u17
    pairs = [senses(p, ground) for p in ["J23.5","J23.7"] for ground in ["J23.6","J23.8"]]
    result["Worst J23 to U13 effective threshold"] = max(x[0] for x in pairs)
    result["Worst J23 to U17 effective threshold"] = max(x[1] for x in pairs)
    # The J23 reference cancels when comparing a module against its supervisor.
    threshold = min(senses("J23.5","J23.6"))
    for connector in (19,20,21,22,14):
        pin = 6 if connector == 14 else 1
        port = f"J{connector}"
        result[f"U13/U17 to {port}"] = (rs[f"{port}.{pin}"]-rs["J23.5"]
                                          + g[f"{port}.2"]-g["J23.6"] - threshold)
    for connector in (7,8,9,10,11,13,14):
        pairs = [(1,3),(2,13)] if connector == 11 else [(1,2)]
        for positive, ground in pairs:
            port = f"J{connector}"
            result[f"MCU 3V3 to {port}.{positive}/{ground}"] = (
                drop("+3V3","J1.16",f"{port}.{positive}") + g[f"{port}.{ground}"]-g["J1.8"])
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("raster", type=Path)
    parser.add_argument("--cell-mm", type=float, default=.25)
    args = parser.parse_args()
    geom = json.loads((args.raster/"geometry.json").read_text(encoding="utf-8"))
    block = round(args.cell_mm * geom["scale"])
    if block < 2 or abs(block / geom["scale"] - args.cell_mm) > 1e-8:
        parser.error("cell size must contain a whole number (at least two) of raster samples")
    copper = [geom["copper_um"][n] for n in ("F.Cu","In1.Cu","In2.Cu","B.Cu")]
    potentials = {}
    for name in geom["rails"]:
        potentials[name] = solve(args.raster / name, block, copper)
    report = dict(board_sha256=geom["board_sha256"], cell_mm=args.cell_mm, units="mV",
                  combined=metrics(potentials), node_potentials=potentials)
    output = args.raster / f"dc-{args.cell_mm:.3f}mm.json"
    output.write_text(json.dumps(report, indent=2), encoding="utf-8")
    for label, value in report["combined"].items():
        print(f"{label:45s} {value:8.3f} mV")
    print(output)


if __name__ == "__main__":
    main()
