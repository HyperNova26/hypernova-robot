# SPDX-License-Identifier: CERN-OHL-S-2.0
"""Export filled four-layer power artwork with KiCad 10.0.6 Python and Pillow."""
import argparse
import hashlib
import json
import re
from pathlib import Path

from PIL import Image, ImageDraw
import pcbnew


RAILS = (
    "GND", "+3V3", "+3V3_RS485", "EXT_5V_IN", "EXT_5V_FUSED",
    "J17_DAMPED", "SURGE_SOURCE", "J17_ISENSE", "J17_PROTECTED",
    "RS_BUCK_VIN", "BOOST_6V", "E5V_REG", "E5V_PROTECTED",
)
LAYERS = (pcbnew.F_Cu, pcbnew.In1_Cu, pcbnew.In2_Cu, pcbnew.B_Cu)
SCALE = 40  # raster samples per millimetre


def make_raster(board, folder, rail, origin, size):
    folder.mkdir(exist_ok=True)
    pads = [pad for pad in board.GetPads() if pad.GetNetname() == "/" + rail]
    tracks = [item for item in board.GetTracks() if item.GetNetname() == "/" + rail]
    if not pads:
        raise ValueError(f"Missing net /{rail}")

    def pixel(pos):
        return (round((pcbnew.ToMM(pos.x) - origin[0]) * SCALE),
                round((pcbnew.ToMM(pos.y) - origin[1]) * SCALE))

    def draw_polygon(draw, poly):
        for i in range(poly.OutlineCount()):
            outline = poly.COutline(i)
            points = [pixel(outline.CPoint(j)) for j in range(outline.PointCount())]
            if len(points) > 2:
                draw.polygon(points, fill=1)
            for hole in range(poly.HoleCount(i)):
                path = poly.CHole(i, hole)
                points = [pixel(path.CPoint(j)) for j in range(path.PointCount())]
                if len(points) > 2:
                    draw.polygon(points, fill=0)

    def disc(draw, pos, radius):
        x, y = pixel(pos)
        draw.ellipse((x - radius, y - radius, x + radius, y + radius), fill=1)

    contacts = []
    for pad in pads:
        active = [i for i, layer in enumerate(LAYERS) if pad.IsOnLayer(layer)]
        if active:
            drill = pcbnew.ToMM(min(pad.GetDrillSize().x, pad.GetDrillSize().y))
            contacts.append(dict(xy=pixel(pad.GetPosition()), layers=active, drill=drill,
                                 pin=f"{pad.GetParentFootprint().GetReference()}.{pad.GetNumber()}"))
    for track in tracks:
        if isinstance(track, pcbnew.PCB_VIA):
            active = [i for i, layer in enumerate(LAYERS) if track.IsOnLayer(layer)]
            contacts.append(dict(xy=pixel(track.GetPosition()), layers=active,
                                 drill=pcbnew.ToMM(track.GetDrillValue()), pin=None))
    for i, layer in enumerate(LAYERS):
        image = Image.new("1", size)
        draw = ImageDraw.Draw(image)
        for zone in board.Zones():
            if zone.GetIsRuleArea() or zone.GetNetname() != "/" + rail:
                continue
            if zone.GetLayerSet().Contains(layer):
                if not zone.IsFilled():
                    raise ValueError(f"Refill zone {zone.GetZoneName()} before export")
                draw_polygon(draw, zone.GetFilledPolysList(layer))
        for track in tracks:
            if not track.IsOnLayer(layer):
                continue
            if isinstance(track, pcbnew.PCB_VIA):
                disc(draw, track.GetPosition(), pcbnew.ToMM(track.GetWidth(layer)) * SCALE / 2)
            elif isinstance(track, pcbnew.PCB_ARC):
                poly = pcbnew.SHAPE_POLY_SET()
                track.TransformShapeToPolygon(poly, layer, 0, pcbnew.FromMM(.01), pcbnew.ERROR_INSIDE)
                draw_polygon(draw, poly)
            else:
                width = round(pcbnew.ToMM(track.GetWidth()) * SCALE)
                draw.line([pixel(track.GetStart()), pixel(track.GetEnd())], fill=1, width=width)
                disc(draw, track.GetStart(), width / 2)
                disc(draw, track.GetEnd(), width / 2)
        for pad in pads:
            if pad.IsOnLayer(layer):
                draw_polygon(draw, pad.GetEffectivePolygon(layer))
        image.save(folder / f"{i}.png")
    (folder / "contacts.json").write_text(json.dumps(contacts), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("board", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if pcbnew.GetBuildVersion() != "10.0.6":
        raise ValueError("This revision was validated with KiCad 10.0.6")
    board = pcbnew.LoadBoard(str(args.board.resolve()))
    if board.GetCopperLayerCount() != 4:
        raise ValueError("Expected four copper layers")
    raw = args.board.read_bytes()
    thickness = {}
    for name, value in re.findall(rb'\(layer "(F\.Cu|In1\.Cu|In2\.Cu|B\.Cu)"\s+\(type "copper"\)\s+\(thickness ([.\d]+)\)', raw):
        thickness[name.decode()] = float(value) * 1000
    if thickness != {"F.Cu": 35, "In1.Cu": 17.5, "In2.Cu": 17.5, "B.Cu": 35}:
        raise ValueError(f"Unexpected copper stack: {thickness}")
    edges = board.GetBoardEdgesBoundingBox()
    origin = [pcbnew.ToMM(edges.GetLeft()) - 1, pcbnew.ToMM(edges.GetTop()) - 1]
    size = tuple(round((pcbnew.ToMM(v) + 2) * SCALE) for v in (edges.GetWidth(), edges.GetHeight()))
    args.output.mkdir(parents=True, exist_ok=True)
    for rail in RAILS:
        make_raster(board, args.output / rail, rail, origin, size)
    metadata = dict(scale=SCALE, bounds=size, origin=origin, copper_um=thickness,
                    board_sha256=hashlib.sha256(raw).hexdigest(), rails=RAILS, kicad=pcbnew.GetBuildVersion())
    (args.output / "geometry.json").write_text(json.dumps(metadata, indent=2), encoding="utf-8")
    print("Exported", metadata["board_sha256"], "to", args.output)


if __name__ == "__main__":
    main()
