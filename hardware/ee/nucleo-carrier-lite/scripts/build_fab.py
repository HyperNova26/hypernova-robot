#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Verify Rev L3 and export bare-board and Stage 3 packages with KiCad 10.0.6."""
import argparse
from collections import Counter, defaultdict
import csv
import math
import hashlib
import itertools
import json
import re
import struct
import subprocess
import sys
import tempfile
import zipfile
import zlib
from pathlib import Path

sys.dont_write_bytecode = True
from build_pcb import WIDTH, HEIGHT
from check_a02_clearance import (
    TOKEN, Edge, Shape, graphic_geometry, shape_distance, arc_edges, box, children, disk, field, pad_geometry, parse_sexpr,
    polygon, read_component, rotation, union_distance, xy,
)

ROOT = Path(__file__).resolve().parents[1]
KICAD = ROOT / 'kicad'
NAME = 'nucleo-carrier-lite'
BOARD = KICAD / (NAME + '.kicad_pcb')
SCH = KICAD / (NAME + '.kicad_sch')
CLI = Path(r'C:\Program Files\KiCad\10.0\bin\kicad-cli.exe')
COPPER = ('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu')
LAYERS = (*COPPER, 'F.Mask', 'B.Mask', 'F.SilkS', 'B.SilkS', 'F.Paste', 'B.Paste', 'Edge.Cuts')
TITLES = ('HyperNova EE', 'STM32 Nucleo Carrier Board')
PURCHASE = 'HyperNova_CarrierLite_PCBA3단계_남은구매BOM.csv'
LEGS = ('J7','J8','J9','J10')
TOP_COUNT, PASTE_COUNT = 121, 324
# L2 KiCad XML transfer, sorted by header and numeric pin. Include NCs and
# passive+no_connect types so a previously unused GPIO cannot silently move.
L2_MORPHO_SHA256 = '00aba29c31cbd6279fb5e0b383c0ef14411750ccdbefea02d68f2afdd1b761fa'


def check(condition, description):
    if not condition:
        raise ValueError(description)


def cli(*args):
    subprocess.run([str(CLI), *map(str, args)], check=True, cwd=KICAD)


def board_items(text):
    """Yield original text for direct children to plot unaltered KiCad logo glyphs."""
    level = 0
    start = 0
    for token in TOKEN.finditer(text):
        if token[0] == '(':
            if level == 1:
                start = token.start()
            level += 1
        elif token[0] == ')':
            level -= 1
            if level == 1:
                yield text[start:token.end()]


def face(node):
    return field(node, 'layer', [''])[0]


def located(node):
    at = field(node, 'at')
    origin, axis = xy(at), rotation(at)
    return lambda p: origin + axis * p


def envelope(origin, axis, bounds):
    x0, y0, x1, y1 = bounds
    return box(origin + axis * complex((x0+x1)/2, (y0+y1)/2), axis, x1-x0, y1-y0)


def modules(fps):
    """Measure pad coordinates in the final PCB. Body offsets are measured from pin 1."""
    def pins(ref):
        fp = fps[ref]
        place = located(fp)
        return {p[1]: place(xy(field(p, 'at'))) for p in children(fp, 'pad')}

    def basis(ref, a, b, span):
        pads = pins(ref)
        delta = pads[b] - pads[a]
        check(abs(abs(delta)-span) < 0.001, f'{ref} pins {a}-{b}: expected {span} mm')
        return delta / abs(delta)

    p = pins('J11')
    axis = basis('J11', '1', '2', 2.54)
    for ref, offset in (('J11', 0), ('J12', 60.96)):
        observed = pins(ref)
        check(len(observed) == 38, f'{ref} needs 38 pads')
        for i in range(38):
            row, col = divmod(i, 2)
            expected = p['1'] + axis * complex(offset + 2.54*col, 2.54*row)
            check(abs(observed[str(i+1)]-expected) < 0.001, f'{ref}.{i+1} mating orientation')
    result = {'Nucleo': envelope(p['1'], axis, (-3.25, -31.74, 66.75, 50.76))}
    check(not set(fps).intersection(('J3','J4','J5','J6')), 'obsolete breakout socket')
    p = pins('J13')
    axis = basis('J13', '1', '4', 7.62) / 1j
    for n in range(1, 5):
        check(abs(pins('J14')[str(5-n)]-p[str(n)]-20.32*axis) < 0.001, f'FA249 row at {n}')
    result['FA249'] = envelope(p['1'], axis, (-1.34,-1.19,21.66,8.81))
    p = pins('J16')
    check(fps['J16'][1]=='Connector_PinSocket_2.54mm:PinSocket_1x09_P2.54mm_Vertical', 'J16 socket')
    pads = list(children(fps['J16'], 'pad'))
    nets = ('MCU_3V3','GND','IMU_MISO_J16','IMU_MOSI_J16','IMU_SCK_J16',
            'IMU_CS_ACC','IMU_CS_GYR','IMU_INT1_ACC','IMU_INT3_GYR')
    check(len(pads)==len(nets) and set(p)==set('123456789'), 'J16 needs nine numbered pads')
    for pad in pads:
        n = pad[1]
        check(pad[2]=='thru_hole' and pad[3]==('rect' if n=='1' else 'circle'), f'J16.{n} pad')
        if n=='1':
            size = xy(field(pad,'size'))
            check(size.real==size.imag, 'J16.1 requires a square VCC pad')
        check(field(pad,'net')[-1]==nets[int(n)-1], f'J16.{n} net')
        check(abs(p[n]-p['1']-(int(n)-1)*2.54)<0.001, f'J16.{n} must run east on 2.54 mm pitch')
    # The upright module is centred on the 20.32 mm span. Reserve its switch to the east.
    result['BMI088'] = envelope((p['1']+p['9'])/2, 1, (-13,-2.5,15,2.5))
    for ref in ('PS1','PS2'):
        p = pins(ref)
        axis = basis(ref, '1', '3', 5.08)
        check(abs(p['2']-p['1']-axis*2.54) < 0.001, f'{ref} center pin')
        # Murata OKI-78SR vertical (KiCad 10 Converter_DCDC F.Fab extrema).
        # 0.41 x 0.34 in envelope, pin row 0.21 in from the north face.
        result[ref] = envelope(p['1'], axis, (-2.667,-5.334,7.747,3.302))
    return result


def logo_plot(board, raw, work):
    """Plot just the two texts and dividing line. Measure unmasked ink including stroke width."""
    selected = {}
    for side in ('F.SilkS', 'B.SilkS'):
        texts = []
        for title in TITLES:
            found = [n for n in children(board,'gr_text') if n[1]==title and face(n)==side]
            check(len(found)==1, f'expected one {title} on {side}')
            mirrored = 'mirror' in field(field(found[0], 'effects'), 'justify', [])
            check(mirrored == side.startswith('B'), f'{side} {title} mirroring')
            texts.append(found[0])
        centers = [xy(field(t,'at')) for t in texts]
        ys = sorted(c.imag for c in centers)
        center_x = sum(c.real for c in centers)/2
        lines = []
        for line in children(board, 'gr_line'):
            if face(line)!=side:
                continue
            a, b = (xy(field(line,k)) for k in ('start','end'))
            if ys[0]<a.imag<ys[1] and a.imag==b.imag and min(a.real,b.real)<center_x<max(a.real,b.real):
                lines.append(line)
        check(len(lines)==1, f'{side} requires a single dividing hairline')
        selected[side] = [*texts, lines[0]]
    members = {id(n) for group in selected.values() for n in group}
    sources = [v for n,v in zip(board[1:], raw, strict=True)
               if n[0] in ('version','generator','layers','general','setup','paper')
               or (n[0] in ('gr_line','gr_arc') and face(n)=='Edge.Cuts') or id(n) in members]
    probe = work/'ink.kicad_pcb'
    probe.write_text('(kicad_pcb\n'+'\n'.join(sources)+'\n)', encoding='utf-8')
    cli('pcb','export','gerbers','-l','F.SilkS,B.SilkS','-o',work,probe)
    rectangles = {}
    for side, ext in (('F.SilkS','.gto'),('B.SilkS','.gbo')):
        data = next(work.glob('*'+ext)).read_text('ascii')
        check('%FSLAX46Y46*%' in data and '%MOMM*%' in data, 'unexpected Gerber coordinate format')
        apertures = {int(n):float(d)/2 for n,d in re.findall(r'%ADD(\d+)C,([\d.]+)\*%',data)}
        xs, ys, radius = [], [], None
        for line in data.splitlines():
            select = re.fullmatch(r'D(\d+)\*',line)
            if select:
                radius = apertures[int(select[1])]
            match = re.fullmatch(r'X(-?\d+)Y(-?\d+)D0[12]\*',line)
            if match:
                check(radius is not None,'missing stroke aperture')
                x,y = int(match[1])/1e6, -int(match[2])/1e6
                xs.extend((x-radius,x+radius))
                ys.extend((y-radius,y+radius))
        check(len(xs)>100, f'{side} logo failed to plot')
        rectangles[side] = envelope(0j,1,(min(xs),min(ys),max(xs),max(ys)))
    return rectangles


def edge_gap(p):
    """Signed distance to the R3 outline, positive inside."""
    dx = abs(p.real-WIDTH/2)-WIDTH/2+3
    dy = abs(p.imag-HEIGHT/2)-HEIGHT/2+3
    return 3 - math.hypot(max(dx,0),max(dy,0)) - min(max(dx,dy),0)


def feature_clearance(shape):
    # The inset board is convex. A straight segment is inside if both ends
    # are inside. For a quadrant arc also bound its enclosing rectangle.
    values = []
    for e in shape.edges:
        values.extend((edge_gap(e.a),edge_gap(e.b)))
        if e.center is not None:
            values.extend((edge_gap(complex(e.a.real,e.b.imag)),edge_gap(complex(e.b.real,e.a.imag))))
    return min(values)-shape.radius


def manufacturing(board, fps):
    check(field(field(board,'title_block'),'rev') == ['L3'], 'PCB revision')
    settings = json.loads(BOARD.with_suffix('.kicad_pro').read_text('utf-8'))
    check(settings['board']['design_settings']['rules']['min_copper_edge_clearance'] >= .5,
          'project copper edge rule')
    copper, lands, bodies, legends = [], [], [], []
    tracks, via_edges, connectors = [], [], {}
    def inspect_text(node):
        if face(node) not in ('F.SilkS','B.SilkS') or field(node,'hide',[]) == ['yes']:
            return
        font = field(field(node,'effects'),'font')
        size = min(map(float,field(font,'size')))
        thickness = float(field(font,'thickness')[0])
        check(size >= 1 and thickness >= .15, f'undersized silk {node[1:3]}')
        legends.append((size,thickness))

    for node in board[1:]:
        if node[0] in ('gr_text','gr_text_box'):
            inspect_text(node)
        if node[0].startswith('gr_') and face(node) in COPPER:
            copper.extend(feature_clearance(s) for s in graphic_geometry([node],lambda p:p,body=False))
    for ref,fp in fps.items():
        place = located(fp)
        smd = False
        for node in fp:
            if not isinstance(node,list):
                continue
            if node[0] in ('property','fp_text','fp_text_box'):
                inspect_text(node)
            elif node[0].startswith('fp_') and face(node) in COPPER:
                copper.extend(feature_clearance(s) for s in graphic_geometry([node],place,body=False))
        for p in children(fp,'pad'):
            if p[2]=='np_thru_hole':
                continue
            for side in COPPER:
                if not set(field(p,'layers')).intersection((side,'*.Cu','F&B.Cu')):
                    continue
                for shape in pad_geometry(p,place,side):
                    copper.append(feature_clearance(shape))
                    if p[2]=='smd':
                        lands.append((ref,p[1],shape))
                        smd = True
            if p[2]=='smd' and field(p,'net',[''])[-1]=='GND':
                check(field(p,'zone_connect',['0'])[0] in ('0','1'), f'{ref} solid ground pad')
        if ref.startswith('J') or (smd and not ref.startswith('TP')):
            graphics = [g for g in fp if isinstance(g,list) and g[0].startswith('fp_')
                        and not g[0].startswith('fp_text') and face(g)=='F.Fab']
            body = graphic_geometry(graphics,place,body=True)
            check(body, f'{ref} missing F.Fab body')
            gap = min(map(feature_clearance,body))
            if ref.startswith('J'):
                check(gap>=3-1e-6,f'{ref} housing only {gap:.6f} mm from edge')
                connectors[ref] = round(gap,6)
            if smd:
                check(gap >= 2.5-1e-6,f'{ref} body only {gap:.6f} mm from edge')
                bodies.append((gap,ref))
    check(legends and bodies and lands,'missing silk, SMD bodies or pads')
    visible = {' '.join(t[1].split()) for t in children(board,'gr_text') if face(t)=='F.SilkS'}
    required = {'PS1 5V (I50115) 1:VIN 2:G 3:OUT','PS2 3V3 (I33115) 1:VIN 2:G 3:OUT',
                'JP5=E5V ONLY (NO USB+12V)','TP6 HIGH=TX OFF','12V +/-','H L G','USB',
                'RUN ONLY XH-3P','PIEZO PH-3P 3V3','ESTOP PH-2P','FA249 PIN1 / VCC=COMM VIO=MCU',
                '1:3V3','BMI088V1.0','9:INT3','CAN','RUN','FAULT',*(f'{i} A B G' for i in range(1,5))}
    check(required <= visible, f'missing assembly legends {required-visible}')
    run, = (t for t in children(board,'gr_text') if t[1]=='RUN ONLY XH-3P' and face(t)=='F.SilkS')
    check(field(field(field(run,'effects'),'font'),'bold',[])==['yes'], 'RUN label must be bold')
    check({face(t) for t in children(board,'gr_text') if t[1]=='Rev L3'}=={'F.SilkS','B.SilkS'},
          'Rev L3 required on both sides')
    widths = {}
    rails = {'VIN12_RAW','VIN12_FUSED','VIN12_PROT','E5V_RAW','E5V','COMM_RAW','COMM_3V3'}
    for item in board[1:]:
        if item[0] not in ('segment','arc'):
            continue
        a,b = (xy(field(item,k)) for k in ('start','end'))
        width = float(field(item,'width')[0])
        edges = [Edge(a,b)] if item[0]=='segment' else arc_edges(a,xy(field(item,'mid')),b)
        net = field(item,'net',[''])[-1]
        gap = feature_clearance(Shape(edges,width/2))
        check(gap>=3-1e-6,f'{net} trace {a} to {b} only {gap:.6f} mm from edge')
        tracks.append(gap)
        copper.append(gap)
        if net in rails:
            check(1.2<=width<=1.6,f'{net} trace width {width}')
            widths.setdefault(net,set()).add(width)
    check(set(widths)==rails,'missing power trunks')
    zone_gap = float('inf')
    for z in children(board,'zone'):
        if field(z,'keepout',[]):
            continue
        if face(z)=='F.Cu' and field(z,'net')[-1]=='GND':
            check(not any(v in ('yes','no','thru_hole_only') for v in field(z,'connect_pads')),
                  'F.Cu GND thermal relief required')
        # Inspect both source polygons and every contour of the saved fill.
        for contour in (*children(z,'polygon'), *children(z,'filled_polygon')):
            pts = field(contour,'pts')
            check(all(p[0]=='xy' for p in pts), 'unsupported zone vertex')
            clearance = min(edge_gap(xy(p[1:])) for p in pts)
            zone_gap = min(zone_gap,clearance)
            copper.append(clearance)
    check(zone_gap >= .60-2e-6, f'zone inset {zone_gap:.6f} mm')
    comm, = (z for z in children(board,'zone') if face(z)=='In1.Cu' and field(z,'net',[''])[-1]=='COMM_3V3')
    plane = polygon([xy(p[1:]) for p in field(field(comm,'polygon'),'pts')])
    output = next(p for p in children(fps['F3'],'pad') if p[1]=='2')
    f3 = located(fps['F3'])(xy(field(output,'at')))
    depths, gaps = [], []
    for via in children(board,'via'):
        at = xy(field(via,'at'))
        if field(via,'net',[''])[-1]=='COMM_3V3' and abs(at-f3)<4:
            depth = min(abs(e.nearest(at)-at) for e in plane.edges)
            check(plane.inside_core(at) and depth>=1, f'F3 tap outside plane margin at {at}')
            depths.append(depth)
        drill = float(field(via,'drill')[0])
        check(abs(drill-.30)<1e-6,f'via at {at} has {drill} mm drill')
        gap = edge_gap(at)-float(field(via,'size')[0])/2
        check(gap>=3-1e-6,f'via at {at} only {gap:.6f} mm from edge')
        via_edges.append(gap)
        copper.append(gap)
        hole = disk(at,drill/2)
        for ref,pin,land in lands:
            l,t,r,b = land.bounds
            if not (l-1 <= at.real <= r+1 and t-1 <= at.imag <= b+1):
                continue
            gap = shape_distance(hole,land)[0]
            check(gap >= .20-1e-7,f'drill at {at} to {ref}.{pin} only {gap:.6f} mm')
            gaps.append(gap)
    check(min(copper) >= .50-1e-6,f'copper to edge {min(copper):.6f} mm')
    check(gaps,'no local drill/pad pairs measured')
    check(len(depths)>=2,'F3 requires parallel plane taps')
    return dict(smd_count=len(bodies), smd_body_edge_mm=round(min(bodies)[0],6),
                closest_smd=min(bodies)[1], via_count=len(list(children(board,'via'))),
                f3_taps=len(depths), minimum_f3_plane_depth_mm=round(min(depths),6),
                via_in_pad=0, tangencies=0, minimum_drill_smd_mm=round(min(gaps),6),
                copper_edge_mm=round(min(copper),6),zone_inset_mm=round(zone_gap,6),
                track_edge_mm=round(min(tracks),6),via_edge_mm=round(min(via_edges),6),
                connector_edge_mm=min(connectors.values()),connector_edges_mm=connectors,
                silk_texts=len(legends),minimum_font_mm=min(s for s,t in legends),
                minimum_stroke_mm=min(t for s,t in legends),
                power_widths_mm={n:sorted(widths[n]) for n in sorted(widths)})


def silk_shapes(path):
    """Read untrimmed KiCad 10 silk Gerbers in board coordinates, including glyph strokes."""
    data = path.read_text('ascii')
    check('%FSLAX46Y46*%' in data and '%MOMM*%' in data, 'silk Gerber unit format')
    apertures = {int(n):float(d)/2 for n,d in re.findall(r'%ADD(\d+)C,([\d.]+)\*%',data)}
    radius, last, mode, region = None, None, 1, None
    for line in data.splitlines():
        if line in ('G01*','G02*','G03*'):
            mode = int(line[2])
        elif line == 'G36*':
            region = []
        elif line == 'G37*':
            yield polygon(region)
            region = None
        elif select := re.fullmatch(r'D(\d+)\*',line):
            radius = apertures[int(select[1])]
        elif line.startswith('X'):
            m = re.fullmatch(r'X(-?\d+)Y(-?\d+)(?:I(-?\d+)J(-?\d+))?D0([123])\*',line)
            check(m is not None, f'unrecognised silk motion {line}')
            end = complex(int(m[1]),-int(m[2]))/1e6
            if region is not None:
                check(m[3] is None, 'curved silk region')
                region.append(end)
            elif m[5]=='3':
                yield disk(end,radius)
            elif m[5]=='1':
                if mode==1:
                    yield Shape([Edge(last,end)],radius)
                else:
                    c = last+complex(int(m[3]),-int(m[4]))/1e6
                    start = math.atan2((last-c).imag,(last-c).real)
                    stop = math.atan2((end-c).imag,(end-c).real)
                    direction = 1 if mode==2 else -1
                    sweep = (direction*(stop-start))%math.tau or math.tau
                    mid = start+direction*sweep/2
                    point = c+abs(last-c)*complex(math.cos(mid),math.sin(mid))
                    if end==last:
                        yield Shape([Edge(c+v*abs(last-c),c+v*1j*abs(last-c),c)
                                     for v in (1,1j,-1,-1j)], radius)
                    else:
                        yield Shape(arc_edges(last,point,end),radius)
            last = end
    check(region is None and last is not None,'invalid silk Gerber')


def check_ink(work,board,copper):
    # Plot *without* mask subtraction. Clipping a label must not hide a collision.
    folder = work/'full-ink'
    folder.mkdir()
    cli('pcb','export','gerbers','-l','F.SilkS,B.SilkS','-o',folder,BOARD)
    holes = [disk(xy(field(v,'at')),float(field(v,'drill')[0])/2) for v in children(board,'via')]
    def cells(s):
        l,t,r,b = s.bounds
        return itertools.product(range(math.floor(l),math.floor(r)+1),range(math.floor(t),math.floor(b)+1))
    for side,ext in (('F.Cu','gto'),('B.Cu','gbo')):
        index = {}
        for obs in holes+copper[side]:
            for cell in cells(obs):
                index.setdefault(cell,[]).append(obs)
        for stroke in silk_shapes(next(folder.glob('*.'+ext))):
            for cell in cells(stroke):
                for obs in index.get(cell,()):
                    check(shape_distance(stroke,obs)[0]>1e-6,
                          f'{side} ink {stroke.bounds} overlaps pad or drill {obs.bounds}')


def pin_map(fp):
    """Map a numbered footprint's pads to its net names and board coordinates."""
    place = located(fp)
    pins = {}
    for pad in children(fp,'pad'):
        p = place(xy(field(pad,'at')))
        # Match KiCad's nanometre grid after rotating the footprint.
        pins[pad[1]] = (field(pad,'net',[''])[-1],complex(round(p.real,6),round(p.imag,6)))
    return pins


def plane_voids(points, track):
    """Intersect the track centreline with a KiCad filled polygon including its holes."""
    a, v = track.a, track.b-track.a
    # In these coordinates the segment runs from 0 to 1 on the real axis.
    # Even/odd intersections cancel the doubled edges that join island cutouts.
    cuts = []
    p = (points[-1]-a)/v
    for point in points:
        q = (point-a)/v
        if (p.imag>0)!=(q.imag>0):
            cuts.append(p.real-p.imag*(q.real-p.real)/(q.imag-p.imag))
        p = q
    cuts.sort()
    check(len(cuts)%2==0, 'unbalanced filled plane contour')
    for left,right in zip([-1]+cuts[1::2],cuts[::2]+[2]):
        start,end = max(0,left),min(1,right)
        if (end-start)*abs(v)>1e-6:
            yield a+start*v,a+end*v


def spi_routes(board, fps):
    """Sum both point-to-point copper runs. Barrel depth and the resistor are excluded."""
    runs, vias, holes = defaultdict(list), Counter(), defaultdict(list)
    for ref in ('J12','J16'):
        for p in children(fps[ref],'pad'):
            net = field(p,'net')[-1]
            holes[net].append((located(fps[ref])(xy(field(p,'at'))),float(field(p,'size')[0])/2))
    for node in board[1:]:
        if node[0] not in ('segment','arc','via'):
            continue
        net = field(node,'net')[-1]
        if node[0]=='via':
            vias[net] += 1
            holes[net].append((xy(field(node,'at')),float(field(node,'size')[0])/2))
        else:
            check(face(node) in ('F.Cu','B.Cu'), 'tracks on an internal plane')
            if net.startswith(('IMU_SCK','IMU_MOSI','IMU_MISO')):
                check(node[0]=='segment', f'unsupported SPI arc on {net}')
                track = Edge(xy(field(node,'start')),xy(field(node,'end')))
                runs[net].append((face(node),track,float(field(node,'width')[0])))
    # Check each route's full width against the In1 and In2 zone boundaries,
    # then its centreline against the actual refilled copper on both planes.
    planes = [z for z in children(board,'zone') if not field(z,'keepout',[])]
    gnd, = (z for z in planes if face(z)=='In2.Cu')
    check(field(gnd,'net')==['GND'] and 'yes' in field(gnd,'connect_pads'), 'solid In2 GND plane')
    def outline(z):
        return polygon([xy(pt[1:]) for pt in children(field(field(z,'polygon'),'pts'),'xy')])
    sck = pin_map(fps['J12'])['11'][1]
    mcu, = (z for z in planes if face(z)=='In1.Cu' and field(z,'net')==['MCU_3V3']
            and outline(z).inside_core(sck))
    references = []
    for z in (gnd,mcu):
        fills = list(children(z,'filled_polygon'))
        check(len(fills)==1, f'refill required or split {face(z)} plane')
        pts = [xy(pt[1:]) for pt in children(field(fills[0],'pts'),'xy')]
        clearance = float(field(field(z,'connect_pads'),'clearance')[0])
        references.append((face(z),outline(z),pts,clearance))

    routes = {}
    for net,ref,morpho,imu in (('IMU_SCK','R69','11','5'),('IMU_MOSI','R70','15','4'),
                               ('IMU_MISO','R71','13','3')):
        nets = (net,net+'_J16')
        check(pin_map(fps['J12'])[morpho][0]==net and pin_map(fps['J16'])[imu][0]==nets[1],
              f'{net} end pins')
        source = 1 if net=='IMU_MISO' else 0
        resistor = pin_map(fps[ref])
        check([resistor[p][0] for p in ('1','2')]==[nets[source],nets[1-source]],
              f'{ref} driver connection')
        lengths = [sum(abs(t.a-t.b) for _,t,_ in runs[n]) for n in nets]
        total = sum(lengths)
        check(min(lengths)>0 and total<=65, f'{net} copper length {total:.4f} mm')
        check(lengths[source]<=5, f'{ref} too far from {net} driver')
        for n in nets:
            for side,t,width in runs[n]:
                for layer,plane,points,clearance in references:
                    check(plane.inside_core(t.a)
                          and shape_distance(Shape([t],width/2),Shape(plane.edges))[0]>1e-6,
                          f'{side} {n} crosses {layer} split: {t.a} -> {t.b}')
                    for a,b in plane_voids(points,t):
                        # Only this very net's PTH and transition antipads may interrupt
                        # the return. Allow 5 µm extra for KiCad's circular approximation.
                        check(any(max(abs(a-p),abs(b-p))<=r+clearance+.005 for p,r in holes[n]),
                              f'{side} {n} over {layer} void: {a} -> {b}')
        routes[net] = dict(length_mm=round(total,6), driver_to_resistor_mm=round(lengths[source],6),
                           vias=sum(vias[n] for n in nets),
                           back_mm=round(sum(abs(t.a-t.b) for n in nets
                                             for side,t,_ in runs[n] if side=='B.Cu'),6))
    return routes


def reset_buffer(fps):
    """Check every contact on the reset chain, then its ideal settled logic states."""
    expected = {
        'NRST': {'J11.14','TP9.1','R34.1','R74.1'},
        'NRST_GATE': {'R74.2','Q2.1'},
        'NRST_INV_n': {'Q2.3','Q3.1','R72.2'},
        'NRST_BUF': {'Q3.3','R73.2','U1.13'},
    }
    actual = {net:set() for net in expected}
    for ref,fp in fps.items():
        for pad in children(fp,'pad'):
            net = field(pad,'net',[''])[-1]
            if net in actual:
                actual[net].add(f'{ref}.{pad[1]}')
    check(actual==expected, f'NRST buffer connections: {actual}')
    for ref in ('R34','Q2','Q3'):
        check(pin_map(fps[ref])['2'][0]=='GND', f'{ref}.2 GND')
    for ref in ('R72','R73'):
        check(pin_map(fps[ref])['1'][0]=='COMM_3V3', f'{ref}.1 COMM_3V3')
    for ref,value,code in [('R34','470K','C17709'),('D7','BZT52C4V7','C2116'),
                           *((ref,'10K','C17414') for ref in ('R72','R73','R74')),
                           *((ref,'AO3400A','C20917') for ref in ('Q1','Q2','Q3'))]:
        props = {p[1]:p[2] for p in children(fps[ref],'property')}
        check((props['Value'],props['LCSC'])==(value,code), f'{ref} expected {value} {code}')
    check(all(fps[r][1]=='Package_TO_SOT_SMD:SOT-23' for r in ('Q1','Q2','Q3')), 'AO3400A package')

    # 25–55 kΩ MCU pull-up, ±100 nA leakage scenario. The open gate sees
    # R74 and R34 in series, while TP9 measures only the drop across R34.
    supply, bias, series, leakage = 3.3, 470e3, 10e3, 100e-9
    normal = [supply*bias/(pull+bias) for pull in (55e3,25e3)]
    opened = leakage*(bias+series)
    check(normal[0]>1.45 and opened<.65, 'NRST Q2 drive outside assumed threshold margins')
    states = {}
    for name,gate,enabled in [('run',normal[0],True),('reset',0,False),('open',opened,False)]:
        inv = 0 if gate>1.45 else supply
        buf = 0 if inv>1.45 else supply
        check(buf>=2 if enabled else buf<=.8, f'{name} NAND input')
        states[name] = dict(q2_gate_v=round(gate,6), nrst_inv_n_v=inv, nrst_buf_v=buf,
                            u2_if_pb2_run_high='enabled' if enabled else 'Hi-Z')
    return dict(pads={n:sorted(p) for n,p in actual.items()}, ideal_dc=states,
                open_tp9_v=round(leakage*bias,6), run_gate_max_v=round(normal[1],6))


def interfaces(board, fps):
    """Check pin order and local bypass, pull-down, TVS and connector geometry."""
    morpho = sorted((ref,int(p[1]),field(p,'net')[-1],field(p,'pinfunction')[0],
                     field(p,'pintype')[0]) for ref in ('J11','J12') for p in children(fps[ref],'pad'))
    digest = hashlib.sha256(json.dumps(morpho,separators=(',',':')).encode('ascii')).hexdigest()
    check(len(morpho)==76 and digest==L2_MORPHO_SHA256,'Morpho transfer differs from L2')

    def ordered(ref,*nets):
        pins = pin_map(fps[ref])
        check(len(pins)==len(nets), f'{ref} pad count')
        for i,expected in enumerate(nets,1):
            actual = pins[str(i)][0]
            check(actual==expected if expected else actual.startswith(f'unconnected-({ref}-'),
                  f'{ref}.{i}: {actual} instead of {expected or "NC"}')
        return [pins[str(i+1)][1] for i in range(len(pins))]

    ordered('J1','VIN12_RAW','GND')
    run = ordered('J2','RUN_SEND',None,'EXT_INTLK_RET')[2]
    check(any(p[1:3]==['MPN','SMW250-03'] for p in children(fps['J2'],'property')), 'J2 MPN')
    cathode = ordered('D7','EXT_INTLK_RET','GND')[0]
    ordered('R1','E5V','RUN_SEND')
    for ref in ('R2','R68'):
        ordered(ref,'EXT_INTLK_RET','GND')
    can = ordered('J15','CANH','CANL','GND')
    can_term = ordered('R39','CANH','CANL')
    ordered('J23','MCU_3V3',None,'BUZZ_SW')
    ordered('J25','MCU_3V3_PROT','ESTOP_EXT')
    cap = ordered('C10','MCU_3V3','GND')[0]
    bypass = abs(cap-pin_map(fps['J16'])['1'][1])
    check(bypass<=5.000001, f'C10.1 to J16.1 {bypass:.3f} mm')
    # Confirm the actual launches, not just the nearest same-net via or TVS body.
    tracks = defaultdict(set)
    for s in children(board,'segment'):
        if face(s)=='F.Cu':
            a,b = xy(field(s,'start')),xy(field(s,'end'))
            net = field(s,'net')[-1]
            tracks[net,a].add(b)
            tracks[net,b].add(a)
    gnd_vias = {xy(field(v,'at')) for v in children(board,'via') if field(v,'net')==['GND']}
    check(cathode in tracks['EXT_INTLK_RET',run] and abs(cathode-run)<=10,
          'J2.3 requires a direct F.Cu segment to D7.1 within 10 mm')
    def direct_via(p):
        vias = gnd_vias.intersection(tracks['GND',p])
        check(vias, f'missing direct GND via at {p}')
        return round(min(abs(p-q) for q in vias),4)
    for k,net in enumerate(('CANH','CANL')):
        check(can_term[k] in tracks[net,can[k]], f'{net} termination at connector')
    channels, housings = {}, {}
    for i,ref in enumerate(LEGS,1):
        a,b,de = f'RS485_A{i}',f'RS485_B{i}',f'DE{i}'
        j = ordered(ref,a,b,'GND')
        chip = f'U{i+3}'
        u = ordered(chip,f'RO{i}',de,de,f'DI{i}','GND',a,b,'COMM_3V3')
        c = ordered(f'C{i+10}','COMM_3V3','GND')
        pull = ordered(f'R{i+63}',de,'GND')
        tvs = ordered(f'D{i+16}',a,b,'GND')
        term = ordered(f'R{i+34}',a,b)
        ordered(f'D{i+12}',f'BIAS_A{i}','COMM_3V3')
        ordered(f'R{i+4}',f'BIAS_A{i}',a)
        ordered(f'R{i+8}',b,'GND')
        ordered(f'R{i+20}','COMM_3V3',f'RO{i}')
        ordered(f'R{i+24}','COMM_3V3',f'DI{i}')
        check(u[1] in tracks[de,u[2]] and pull[0] in tracks[de,u[2]],
              f'{chip} active-low receiver and DE must share local pull-down')
        check(c[0] in tracks['COMM_3V3',u[7]], f'{chip} bypass must connect directly to VCC')
        check(abs(c[0]-u[7])<=2.500001, f'{chip}.8 to C{i+10}.1 {abs(c[0]-u[7]):.3f} mm')
        for k,net in enumerate((a,b)):
            check(u[5+k].real<tvs[k].real<j[k].real, f'{ref} TVS placement')
            check(j[k] in tracks[net,term[k]] and tvs[k] in tracks[net,term[k]],
                  f'{net} routing must pass through termination and TVS pads')
        channels[chip] = {
            'vcc_bypass_mm':round(abs(c[0]-u[7]),4),
            'de_pull_mm':round(min(abs(pull[0]-p) for p in u[1:3]),4),
            'gnd_via_mm':direct_via(u[4]),
            'tvs_gnd_via_mm':direct_via(tvs[2]),
            'connector_tvs_max_mm':round(max(abs(tvs[k]-j[k]) for k in (0,1)),4),
            'connector_term_max_mm':round(max(abs(term[k]-j[k]) for k in (0,1)),4)}
        housings[ref] = graphic_geometry([g for g in children(fps[ref],'fp_rect') if face(g)=='F.Fab'],
                                         located(fps[ref]),body=True)
        check(housings[ref], f'{ref} missing F.Fab housing')
    pitch_gap = min(union_distance(a,b)[0] for a,b in itertools.combinations(housings.values(),2))
    can_body = graphic_geometry([g for g in children(fps['J15'],'fp_rect') if face(g)=='F.Fab'],
                                located(fps['J15']),body=True)
    can_gap = min(union_distance(body,can_body)[0] for body in housings.values())
    check(can_body and can_gap>=10-1e-6, f'RS485 to CAN plug gap {can_gap:.3f} mm')
    edge = min(feature_clearance(s) for group in housings.values() for s in group)
    check(pitch_gap>=10-1e-6, f'RS485 housing gap {pitch_gap:.3f} mm')
    check(edge>=3-1e-6, f'RS485 housing to board edge {edge:.3f} mm')
    return dict(morpho_l2_pins=len(morpho), morpho_sha256=digest,
                nrst=reset_buffer(fps), j2_d7_mm=round(abs(cathode-run),6), j2_d7_vias=0,
                spi=spi_routes(board,fps), c10_j16_mm=round(bypass,4),
                rs485_can_housing_gap_mm=round(can_gap,4),
                can_term_max_mm=round(max(abs(can_term[k]-can[k]) for k in (0,1)),4),
                rs485=channels, rs485_housing_gap_mm=round(pitch_gap,4),
                rs485_housing_edge_mm=round(edge,4))


def mechanical(work):
    src = BOARD.read_text('utf-8')
    board = parse_sexpr(src)
    check(len(list(children(board,'footprint')))>0, 'empty PCB')
    fps = {next(p[2] for p in children(fp,'property') if p[1]=='Reference'):fp
           for fp in children(board,'footprint')}
    check(len(fps)==len(list(children(board,'footprint'))), 'duplicate reference')
    for refs, count, drill, width in (
        (('J1','J2',*LEGS,'J15','J24'), 25, 1.05, 1.70),
        (('J11','J12'), 76, 1.05, 1.70),
        (('J13','J14','J16'), 17, 1.00, 1.70),
        (('PS1','PS2'), 6, 0.90, 1.65),
    ):
        pads = [p for ref in refs for p in children(fps[ref],'pad')]
        check(len(pads)==count and all(
            p[2]=='thru_hole' and list(map(float,field(p,'drill')))==[drill]
            and min(map(float,field(p,'size')))==width for p in pads),
            f'PTH drill or pad width mismatch for {refs}')
    for ref,fp in fps.items():
        check(face(fp)=='F.Cu', f'back component {ref}')
        check(not re.search(r'0402|1005Metric',fp[1],re.I),f'{ref} 0402 footprint')
    check(set(l[1] for l in field(board,'layers') if l[1].endswith('.Cu'))==set(COPPER),
          'four copper layers required')
    check(abs(float(field(field(board,'general'),'thickness')[0])-1.6)<0.001,'board thickness')
    wanted_thickness = {'F.Cu':0.035,'In1.Cu':0.0175,'In2.Cu':0.0175,'B.Cu':0.035,
                        'dielectric 1':0.18,'dielectric 2':1.115,'dielectric 3':0.18}
    stack = field(field(board,'setup'),'stackup')
    for layer,t in wanted_thickness.items():
        spec, = [row for row in children(stack,'layer') if row[1]==layer]
        check(abs(float(field(spec,'thickness')[0])-t)<1e-5,f'{layer} stackup thickness')
        if layer.startswith('dielectric'):
            check(field(spec,'material')[0].replace('-','').upper()=='FR4', f'{layer} material')
    copper_zones = {c:set() for c in COPPER}
    for z in children(board,'zone'):
        if not field(z,'keepout',[]):
            for l in field(z,'layers',field(z,'layer',[])):
                if l in copper_zones:
                    copper_zones[l].add(field(z,'net')[-1])
    expected_zones = {c:({'E5V','MCU_3V3','COMM_3V3'} if c=='In1.Cu' else {'GND'}) for c in COPPER}
    if 'GND' in copper_zones['In1.Cu']:
        expected_zones['In1.Cu'].add('GND')
    expected_zones['F.Cu'].update(('VIN12_FUSED','VIN12_PROT'))
    check(copper_zones==expected_zones,f'copper zones {copper_zones}')
    check(not any('JLCJLCJLCJLC' in p for p in src.splitlines()),'forbidden order label')
    line_ends, corner_r = [], []
    for n in board[1:]:
        if n[0] in ('gr_line','gr_arc') and face(n)=='Edge.Cuts':
            start,end = (xy(field(n,k)) for k in ('start','end'))
            line_ends.extend((start,end))
            if n[0]=='gr_arc':
                center = arc_edges(start,xy(field(n,'mid')),end)[0].center
                corner_r.append(abs(start-center))
    check(len(line_ends)==16 and len(corner_r)==4 and all(abs(r-3)<0.002 for r in corner_r),'R3 outline')
    xs, ys = [p.real for p in line_ends], [p.imag for p in line_ends]
    X,Y = min(xs),min(ys)
    width,height = max(xs)-X,max(ys)-Y
    check((X,Y,width,height)==(0,0,WIDTH,HEIGHT) and (width,height)==(127,105),
          'expected 127 x 105 mm at board origin')
    metrics = manufacturing(board,fps)
    metrics.update(interfaces(board,fps))
    tp_nets = ('GND','VIN12_PROT','E5V','COMM_3V3','MCU_3V3','OE_DE_n',
               'EXT_INTLK_RET','MCU_TX_EN','NRST','GND','GND')
    for idx,net in enumerate(tp_nets,1):
        fp = fps[f'TP{idx}']
        p, = children(fp,'pad')
        at = located(fp)(xy(field(p,'at')))
        check(field(p,'net')[-1]==net,f'TP{idx} net')
        if idx <= 9:
            check(80<=at.imag<Y+height, f'TP{idx} south probe access')
        else:
            check(p[2]=='thru_hole' and abs(float(field(p,'drill')[0])-.7)<1e-6,f'TP{idx} scope hole')
            nearby = pin_map(fps['J1' if idx==10 else 'J7'])
            check(min(abs(at-pad) for net,pad in nearby.values())<12, f'TP{idx} local ground')
    env = modules(fps)
    ps_gap = shape_distance(env['PS1'],env['Nucleo'])[0]
    check(ps_gap>=2.5-1e-6, f'PS1 to Nucleo {ps_gap:.4f} mm')
    metrics['ps1_nucleo_mm'] = round(ps_gap,6)
    for name,body in env.items():
        a,b,c,d = body.bounds
        check(a>=X and b>=Y and c<=X+width and d<=Y+height, f'{name} outside PCB')
    gaps = [(union_distance([a],[b])[0],na,nb) for (na,a),(nb,b) in itertools.combinations(env.items(),2)]
    closest = min(gaps)
    check(closest[0]>0.001,f'module collision {closest}')
    comps = {r:read_component(fp, ('F.CrtYd','F.Fab'),True,True,False) for r,fp in fps.items()}
    for ref in ('PS1','PS2'):
        for other,comp in comps.items():
            if other!=ref:
                check(union_distance([env[ref]],comp.shapes['F.Cu'])[0]>0.001, f'{other} in {ref} module keepout')
    logos = logo_plot(board, board_items(src), work)
    def housing_gap(body,ref,layer='F.Fab'):
        rects = [g for g in children(fps[ref],'fp_rect') if face(g)==layer]
        check(rects, f'{ref} missing {layer} housing')
        shapes = graphic_geometry(rects,located(fps[ref]),body=True)
        return union_distance([body],shapes)[0]
    imu = env['BMI088']
    j19_gap = housing_gap(imu,'J19')
    check(j19_gap>=2.8-1e-6, f'J16 with switch to J19 {j19_gap:.4f} mm')
    metrics['bmi088_switch_j19_mm'] = round(j19_gap,6)
    imu_gaps = {ref:union_distance([imu],comps[ref].shapes['F.Cu'])[0]
                for ref in ('C10','J15',*LEGS,'D4','D5','D6')}
    imu_gaps.update({name:union_distance([imu],[env[name]])[0] for name in ('Nucleo','FA249')})
    imu_gaps.update(front_logo=union_distance([imu],[logos['F.SilkS']])[0],
                    edge=feature_clearance(imu), east=width-imu.bounds[2])
    check(imu_gaps['east']>=2, 'BMI088 east switch clearance')
    for ref,gap in imu_gaps.items():
        check(0.001<gap<math.inf, f'J16 module clearance to {ref}: {gap:.3f} mm')
    metrics['bmi088_bounds_mm'] = [round(v,3) for v in imu.bounds]
    metrics['bmi088_clearances_mm'] = {ref:round(gap,3) for ref,gap in imu_gaps.items()}
    copper = {s:[] for s in ('F.Cu','B.Cu')}
    for fp in fps.values():
        for p in children(fp,'pad'):
            layers = field(p,'layers')
            for side, shapes in copper.items():
                if side in layers or '*.Cu' in layers or 'F&B.Cu' in layers:
                    shapes.extend(pad_geometry(p,located(fp),side))
    check_ink(work,board,copper)
    vias = [disk(xy(field(v,'at')),float(field(v,'size')[0])/2) for v in children(board,'via')]
    for side,logo in logos.items():
        front = side.startswith('F')
        # The carrier identity on the component side is visible before fitting the Nucleo.
        obstacles = [body for name,body in env.items() if name!='Nucleo']
        obstacles += copper[('F' if front else 'B')+'.Cu'] + vias
        check(union_distance([logo],obstacles)[0]>0.001,f'{side} branding rectangle overlaps module, via or pad')
    zones = list(children(board,'zone'))
    metrics['washer_housing_mm'] = {}
    for ref in ('H1','H2','H3','H4'):
        fp = fps[ref]
        p, = children(fp,'pad')
        center = located(fp)(xy(field(p,'at')))
        check(p[2]=='np_thru_hole' and abs(float(field(p,'drill')[0])-3.2)<0.001,f'{ref} NPTH')
        matching = set()
        for z in zones:
            rules = field(z,'keepout',[])
            if not rules or any(field(rules,k,[''])[0]!='not_allowed' for k in ('tracks','vias','copperpour')):
                continue
            points = [xy(pt[1:]) for pt in children(field(field(z,'polygon'),'pts'),'xy')]
            body = polygon(points)
            if body.inside_core(center) and min(abs(e.nearest(center)-center) for e in body.edges)>=4-1e-6:
                matching.update(field(z,'layers',field(z,'layer',[])))
        check(set(COPPER)<=matching,f'{ref} Ø8.0 all-layer copper exclusion')
        washer = disk(center,4)
        for connector in {'H2':('J7',),'H3':('J15','J23')}.get(ref,()):
            gap = housing_gap(washer,connector)
            check(gap>=(2 if ref=='H2' else 1.5)-1e-6, f'{ref} to {connector} {gap:.4f} mm')
            metrics['washer_housing_mm'][ref+'_'+connector] = dict(
                fab=round(gap,6), courtyard=round(housing_gap(washer,connector,'F.CrtYd'),6))
        if ref=='H2':
            # Allow a mating plug/latch extending 5.5 mm from the centre pin.
            plug = box(pin_map(fps['J7'])['2'][1],1,11,11)
            gap = shape_distance(washer,plug)[0]
            check(gap>=2-1e-6, f'H2 to J7 plug envelope {gap:.4f} mm')
            metrics['washer_housing_mm']['H2_J7']['plug'] = round(gap,6)
        for other,fp2 in fps.items():
            if other!=ref:
                for p2 in children(fp2,'pad'):
                    check(union_distance([washer],pad_geometry(p2,located(fp2),'F.Cu'))[0]>0.001,
                          f'{ref} washer on {other} pad')
    return {**metrics,'ink_collisions':0,'outline_mm':[width,height],'minimum_module_gap_mm':round(closest[0],3),
            'closest_pair':list(closest[1:]),'module_count':len(env),
            'logo_bounds_mm':{s:[round(v,4) for v in shape.bounds] for s,shape in logos.items()},
            '0402_footprints':0,'back_footprints':0,'washer_keepouts':4,'washer_exclusion_mm':8.0}


def gate_reports():
    cli('sch','erc','--severity-all','--format','json','--exit-code-violations',
        '-o',KICAD/'erc.json',SCH)
    cli('pcb','drc','--all-track-errors','--schematic-parity','--refill-zones','--save-board',
        '--severity-all','--format','json','--exit-code-violations','-o',KICAD/'drc.json',BOARD)
    erc,drc = (json.loads((KICAD/name).read_text('utf-8')) for name in ('erc.json','drc.json'))
    check(erc['source']==SCH.name and drc['source']==BOARD.name,'rule check source')
    for report in (erc,drc):
        check(report['kicad_version']=='10.0.6' and set(report['included_severities'])==
              {'error','warning','exclusion'},'incomplete report')
    check(erc['sheets'] and all(not s['violations'] for s in erc['sheets']),'ERC violations')
    check(all(not drc[key] for key in ('violations','unconnected_items','schematic_parity')),'DRC violations')


def center_print_page(path):
    """Center the 1:1 KiCad vector plot on A4 by changing only the PDF page box."""
    pdf = path.read_bytes()
    board = parse_sexpr(BOARD.read_text('utf-8'))
    ends = [xy(field(item,k)) for item in board[1:] if item[0] in ('gr_line','gr_arc')
            and face(item)=='Edge.Cuts' for k in ('start','end')]
    check(ends,'drawing has no board outline')
    x_mm = (max(p.real for p in ends)+min(p.real for p in ends))/2
    y_mm = (max(p.imag for p in ends)+min(p.imag for p in ends))/2
    page_matches = list(re.finditer(rb'(?m)^(\d+) 0 obj\s*<<\s*/Type /Page\b[^\x00]*?endobj', pdf))
    check(len(page_matches)==1,'expected a single KiCad PDF page')
    page = page_matches[0]
    old = re.search(rb'/MediaBox\s*\[\s*0\s+0\s+[\d.]+\s+([\d.]+)\s*\]',page[0])
    check(old and b'/CropBox' not in page[0], 'unexpected KiCad page bounds')
    pt = 72/25.4
    x,y = x_mm*pt, float(old[1])-y_mm*pt
    left,bottom,right,top = x-148.5*pt, y-105*pt, x+148.5*pt, y+105*pt
    newbox = f'/MediaBox [{left:.5f} {bottom:.5f} {right:.5f} {top:.5f}]'.encode('ascii')
    obj = page[0].replace(old[0],newbox)+b'\n'
    trailer = re.search(rb'trailer\s*<<(.*?)>>\s*startxref\s*(\d+)\s*%%EOF\s*$',pdf,re.S)
    check(trailer is not None, 'unsupported PDF cross-reference table')
    at = len(pdf)
    xref = f'xref\n{int(page[1])} 1\n{at:010d} 00000 n \n'.encode('ascii')
    update = (obj+xref+b'trailer\n<<'+trailer[1]+b' /Prev '+trailer[2]+b' >>\nstartxref\n'
              +str(at+len(obj)).encode('ascii')+b'\n%%EOF\n')
    path.write_bytes(pdf+update)

def exact_render_size(path):
    """Losslessly crop KiCad's raytracer tile overscan, retaining native color channels."""
    data = path.read_bytes()
    check(data[:8]==b'\x89PNG\r\n\x1a\n', 'render is not PNG')
    chunks, compressed = [], bytearray()
    pos = 8
    while pos < len(data):
        size, = struct.unpack_from('>I',data,pos)
        tag = data[pos+4:pos+8]
        buf = data[pos+8:pos+8+size]
        check(zlib.crc32(tag+buf)==struct.unpack_from('>I',data,pos+8+size)[0], 'invalid PNG checksum')
        pos += size+12
        if tag==b'IHDR':
            width,height,depth,color,compression,filters,interlace = struct.unpack('>IIBBBBB',buf)
            check(width>=2000 and height>=1600 and depth==8 and color in (2,6) and
                  (compression,filters,interlace)==(0,0,0), 'unsupported renderer output')
            channels = 4 if color==6 else 3
            chunks.append((tag,struct.pack('>IIBBBBB',2000,1600,depth,color,0,0,0)))
        elif tag==b'IDAT':
            compressed.extend(buf)
        elif tag!=b'IEND':
            chunks.append((tag,buf))
    raw = zlib.decompress(compressed)
    stride = width*channels
    check(len(raw)==height*(stride+1),'invalid PNG scanline count')
    left,top = (width-2000)//2, (height-1600)//2
    prev, cropped = bytearray(stride), bytearray()
    for y in range(height):
        at = y*(stride+1)
        mode = raw[at]
        row = bytearray(raw[at+1:at+1+stride])
        if mode==1:  # Sub
            for i in range(channels,stride):
                row[i] = (row[i]+row[i-channels])&255
        elif mode==2:  # Up
            row = bytearray((a+b)&255 for a,b in zip(row,prev))
        elif mode in (3,4):
            for i in range(stride):
                left_byte = row[i-channels] if i>=channels else 0
                up = prev[i]
                if mode==3:
                    predictor = (left_byte+up)//2
                else:  # Paeth
                    upper_left = prev[i-channels] if i>=channels else 0
                    q = left_byte+up-upper_left
                    a,b,c = abs(q-left_byte), abs(q-up), abs(q-upper_left)
                    predictor = left_byte if a<=b and a<=c else up if b<=c else upper_left
                row[i] = (row[i]+predictor)&255
        else:
            check(mode==0,'invalid PNG row filter')
        if top<=y<top+1600:
            cropped.extend(b'\x00')
            cropped.extend(row[left*channels:(left+2000)*channels])
        prev = row
    chunks.extend([(b'IDAT',zlib.compress(cropped,9)),(b'IEND',b'')])
    with path.open('wb') as f:
        f.write(data[:8])
        for tag,buf in chunks:
            f.write(struct.pack('>I',len(buf))+tag+buf+struct.pack('>I',zlib.crc32(tag+buf)))

def previews(target):
    # The 1:1 fit check needs the bodies, holes and actual silk. F.Fab
    # reference/value text would overprint the J16 holes and INT3 legend.
    cli('pcb','export','pdf','--mode-single','--scale','1','--black-and-white',
        '--no-property-popups','--drill-shape-opt','2','--sketch-pads-on-fab-layers',
        '--exclude-refdes','--exclude-value',
        '-l','Edge.Cuts,F.Fab,F.SilkS,F.Mask','-o',target/'check-1to1-print.pdf', BOARD)
    center_print_page(target/'check-1to1-print.pdf')
    pdf = (target/'check-1to1-print.pdf').read_bytes()
    check(pdf.startswith(b'%PDF-') and b'%%EOF' in pdf[-80:], 'incomplete print PDF')
    for name,side,extra in (('top','top',()),('bottom','bottom',()),('iso','top',('--rotate','325,0,35'))):
        img = target / f'render-{name}.png'
        cli('pcb','render','--width','2048','--height','1632','--quality','high','--side',side,
            '--background','opaque',*extra,'-o',img,BOARD)
        exact_render_size(img)
        with img.open('rb') as stream:
            header = stream.read(24)
        check(header[:8]==b'\x89PNG\r\n\x1a\n' and struct.unpack('>II',header[16:24])==(2000,1600), f'{name} render')


def drill_table(archive, board, stage):
    """Compare ZIP Excellon tool sizes and every drill location with the routed PCB."""
    expected = {'PTH':[], 'NPTH':[]}
    for via in children(board,'via'):
        expected['PTH'].append((float(field(via,'drill')[0]),xy(field(via,'at'))))
    for fp in children(board,'footprint'):
        for pad in children(fp,'pad'):
            if pad[2] in ('thru_hole','np_thru_hole'):
                kind = 'PTH' if pad[2]=='thru_hole' else 'NPTH'
                expected[kind].append((float(field(pad,'drill')[0]),located(fp)(xy(field(pad,'at')))))
    table = {}
    for kind,holes in expected.items():
        data = archive.read(f'{NAME}-{kind}.drl').decode('ascii').splitlines()
        check('METRIC' in data and 'G90' in data and 'M30' in data, f'{kind} drill format')
        tools, counts, diameter = {}, Counter(), None
        for line in data:
            if m := re.fullmatch(r'T(\d+)C([\d.]+)',line):
                tools[m[1]] = float(m[2])
            elif m := re.fullmatch(r'T(\d+)',line):
                diameter = tools[m[1]]
            elif m := re.fullmatch(r'X(-?[\d.]+)Y(-?[\d.]+)',line):
                point = complex(float(m[1]), (HEIGHT if stage else 0)-float(m[2]))
                match = next((i for i,(d,p) in enumerate(holes)
                              if d==diameter and abs(point-p)<0.00071),None)
                check(match is not None, f'unexpected {kind} Ø{diameter} at {point}')
                holes.pop(match)
                counts[f'{diameter:.3f}'] += 1
            else:
                check(not line.startswith(('T','X','Y','G85')), f'unknown drill motion {line}')
        check(not holes, f'{kind} drill file missing holes {holes[:3]}')
        table[kind] = dict(sorted(counts.items()))
    return table


def washer_diameters(archive, board, stage):
    """Measure the plotted fills, supplementing pad and routing keepout checks."""
    centers = {}
    for fp in children(board,'footprint'):
        ref = next(p[2] for p in children(fp,'property') if p[1]=='Reference')
        if ref in ('H1','H2','H3','H4'):
            center = located(fp)(xy(field(next(children(fp,'pad')),'at')))
            centers[ref] = center.conjugate() + (HEIGHT*1j if stage else 0)
    check(len(centers)==4, 'expected four washer centers')
    diameters = dict.fromkeys(centers,math.inf)
    # KiCad 10 emits filled zones as linear Conductor regions, with cutouts
    # connected by doubled edges. Use even/odd containment and segment distance.
    for suffix in ('F_Cu.gtl','In1_Cu.g1','In2_Cu.g2','B_Cu.gbl'):
        data = archive.read(f'{NAME}-{suffix}').decode('ascii')
        check('%FSLAX46Y46*%' in data and '%MOMM*%' in data, 'unexpected copper format')
        regions = re.findall(r'%TA.AperFunction,Conductor\*%\s*(?:%TO.N,[^%]+%\s*)?G36\*(.*?)G37\*',
                             data,re.S)
        check(regions, f'no plotted copper fills on {suffix}')
        for region in regions:
            points = []
            for cmd in region.split():
                if cmd=='G01*':
                    continue
                m = re.fullmatch(r'X(-?\d+)Y(-?\d+)D0([12])\*',cmd)
                check(m and m[3]==('1' if points else '2'), f'unexpected copper command {cmd}')
                points.append(complex(int(m[1]),int(m[2]))/1e6)
            fill = polygon(points)
            for ref,center in centers.items():
                check(not fill.inside_core(center), f'{ref} inside {suffix} fill')
                radius = min(abs(e.nearest(center)-center) for e in fill.edges)
                diameters[ref] = min(diameters[ref],2*radius)
    check(all(7.99<=d<math.inf for d in diameters.values()), f'washer copper diameters {diameters}')
    return {ref:round(diameters[ref],6) for ref in sorted(centers)}


def make_zip(work, target, board, stage=False):
    gerbers = work/('stage3' if stage else 'manufacture')
    gerbers.mkdir()
    cli('pcb','export','gerbers','--subtract-soldermask','--disable-aperture-macros','--check-zones',
        *(['--use-drill-file-origin'] if stage else []),
        '-l',','.join(LAYERS),'-o',gerbers,BOARD)
    drill_options = ['--drill-origin','plot'] if stage else ['--generate-map','--map-format','gerberx2']
    cli('pcb','export','drill','--excellon-separate-th',*drill_options,
        '-o',gerbers,BOARD)
    expected = {
        'F_Cu.gtl','In1_Cu.g1','In2_Cu.g2','B_Cu.gbl',
        'F_Mask.gts','B_Mask.gbs','F_Silkscreen.gto','B_Silkscreen.gbo','F_Paste.gtp','B_Paste.gbp',
        'Edge_Cuts.gm1','job.gbrjob','PTH.drl','NPTH.drl','PTH-drl_map.gbr','NPTH-drl_map.gbr',
    }
    if stage:
        expected -= {'PTH-drl_map.gbr','NPTH-drl_map.gbr'}
        outline = (gerbers/(NAME+'-Edge_Cuts.gm1')).read_text('ascii')
        check(f'X3000000Y{int(HEIGHT*1e6)}D0' in outline,'Stage 3 Gerber origin')
    files = sorted(gerbers.iterdir())
    check({f.name for f in files}=={f'{NAME}-{s}' for s in expected},'Gerber/drill member set')
    with zipfile.ZipFile(target,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=9) as archive:
        for f in files:
            data = f.read_bytes()
            check(data.strip(),f'empty fabrication member {f.name}')
            if f.suffix=='.drl':
                check(b'M48' in data and b'M30' in data,'incomplete Excellon drill')
            elif f.suffix=='.gbrjob':
                job = json.loads(data)
                spec = job['GeneralSpecs']
                check(spec['LayerNumber']==4 and spec['BoardThickness']==1.6
                      and spec['ProjectId']['Revision']=='L3','Gerber job board metadata')
            else:
                check(b'M02*' in data[-100:],'incomplete Gerber data')
            info = zipfile.ZipInfo(f.name, date_time=(1980,1,1,0,0,0))
            archive.writestr(info,data,compress_type=zipfile.ZIP_DEFLATED,compresslevel=9)
    with zipfile.ZipFile(target) as archive:
        check(len(archive.infolist())==len(expected) and archive.testzip() is None,'ZIP integrity')
        for suffix,count in (('F_Paste.gtp',PASTE_COUNT),('B_Paste.gbp',0)):
            paste = archive.read(f'{NAME}-{suffix}').splitlines()
            check(paste.count(b'G36*')==paste.count(b'G37*'),f'unclosed region in {suffix}')
            check(sum(s==b'G36*' or s.endswith(b'D03*') for s in paste)==count,
                  f'{suffix} paste land count')
        return drill_table(archive,board,stage), washer_diameters(archive,board,stage)


def sha(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream,'sha256').hexdigest()


def stage3(work, destination, board, results):
    """Build a matched L3 PCBA package. The sourcing CSV stays outside the staging area."""
    import verify_catalog

    folder = destination/'pcba-stage3'
    folder.mkdir(exist_ok=True)
    check(xy(field(field(board,'setup'),'aux_axis_origin'))==HEIGHT*1j,'Stage 3 plot origin')
    with (KICAD/'bom-4ch.csv').open(encoding='utf-8-sig',newline='') as f:
        bom = {r['Reference']:r for r in csv.DictReader(f)
               if r['Scope']=='Carrier' and r['Supplier']=='JLCPCB' and r['Quantity']=='1'}
    groups, rows = {}, {}
    joints = 0
    for fp in children(board,'footprint'):
        check(face(fp)=='F.Cu' and all('B.Paste' not in field(p,'layers') for p in children(fp,'pad')),
              f'Bottom assembly present on {fp[1]}')
        pads = [p for p in children(fp,'pad') if p[2]=='smd' and 'F.Paste' in field(p,'layers')]
        if not pads:
            continue
        props = {p[1]:p[2] for p in children(fp,'property')}
        ref = props['Reference']
        code = props['LCSC']
        check((code,props['MPN'],props['Value'],fp[1]) ==
              tuple(bom[ref][k] for k in ('Supplier SKU','MPN','Value','Footprint')),
              f'Stage 3 BOM mismatch {ref}')
        package = props['Package'].split()[0] if ref.startswith('R') else props['Package']
        if ref=='J22':
            package = 'JST-GH-4P-RA'
        key = (code,props['Value'],package)
        groups.setdefault(key,[]).append(ref)
        p, angle = verify_catalog.placement(fp)
        check(0<=angle<360 and edge_gap(p)>0, f'{ref} CPL placement')
        if ref=='J22':
            check(abs(rotation(field(fp,'at'))-1j)<1e-6,'J22 cable entry must face west')
        rows[ref] = [ref,f'{p.real:.4f}',f'{HEIGHT-p.imag:.4f}','Top',f'{angle:g}']
        joints += len(pads)
    check(set(rows)==set(bom) and len(rows)==results['smd_count']==TOP_COUNT and joints==PASTE_COUNT,
          f'Stage 3 population {len(rows)} SMD, {joints} lands, mismatches {set(rows)^set(bom)}')
    check(len({code for code,_,_ in groups})==len(groups)==30, 'expected 30 distinct Stage 3 SKUs')
    rotations = {ref:float(rows[ref][4]) for ref in ('Q1','Q2','Q3')}
    check(set(rotations.values())=={180}, f'AO3400A CPL rotations {rotations}')
    def order(ref):
        m = re.fullmatch(r'(.*?)(\d+)',ref)
        return (m[1],int(m[2])) if m else (ref,0)
    bom_path, cpl_path = (folder/f'jlcpcb-{kind}-stage3.csv' for kind in ('bom','cpl'))
    with bom_path.open('w',encoding='utf-8',newline='') as f:
        w = csv.writer(f)
        w.writerow(['Comment','Designator','Footprint','LCSC Part #'])
        for (code,value,package),refs in sorted(groups.items()):
            w.writerow([value,','.join(sorted(refs,key=order)),package,code])
    with cpl_path.open('w',encoding='utf-8',newline='') as f:
        w = csv.writer(f)
        w.writerow(['Designator','Mid X','Mid Y','Layer','Rotation'])
        w.writerows(rows[ref] for ref in sorted(rows,key=order))
    for path in (bom_path,cpl_path):
        check(not path.read_text(encoding='utf-8').startswith('\ufeff'), f'{path.name} has a UTF-8 BOM')
    catalog = verify_catalog.audit(BOARD,bom_path,cpl_path)
    check(catalog['net_checks']==catalog['axis_checks']==32, 'polarized pin or rotation coverage')
    results['stage3'] = dict(top_smd=len(rows), bottom_smd=0, paste_lands=joints,
                             unique_lcsc=len(groups), ao3400a_cpl_deg=rotations, catalog=catalog)
    drills, diameters = make_zip(work,folder/(NAME+'-gerber-drill-stage3.zip'),board,stage=True)
    check(diameters==results['washer_copper_free_mm'], 'Stage 3 and bare washer clearances differ')
    check(drills==results['drills_mm'], 'Stage 3 and bare drill tables differ')
    (folder/'pcba_stage3_audit.md').write_text(stage3_readme(results,rows),encoding='utf-8')
    print(f'Stage 3: {len(rows)} Top SMD, {joints} paste lands, {len(groups)} SKUs',flush=True)
    return folder


def stage3_readme(results,rows):
    pcba = results['stage3']
    catalog = pcba['catalog']
    drills = '\n'.join(f'| {kind} | {diameter} | {count} |'
                       for kind,tools in results['drills_mm'].items() for diameter,count in tools.items())
    verified = catalog['verified_polarized']
    listed = catalog['listed']
    dc = results['nrst']['ideal_dc']
    notice = ('실장 전 JLCPCB 미리보기에서 부품 방향과 중심을 다시 대조합니다.' if verified==32 else
              '**발주 보류** · 실장 전에 미확인 부품의 EasyEDA 원점, 핀 번호와 회전각을 확인해야 합니다.')
    return f"""<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# HyperNova Nucleo Carrier Lite · Rev L3 · Stage 3

2026-12-13 · KiCad 10.0.6 · {WIDTH:g} × {HEIGHT:g} × 1.60 mm · 4층 · JLC04161H-7628 · 녹색 솔더 마스크

이 폴더의 Gerber·드릴 ZIP, BOM 및 CPL을 한 세트로 사용합니다. Gerber와 CPL의 원점은 좌하단입니다.
조립 및 전원 인가 전에 [안전 조건과 검증 한계](../../../STATUS.md)를 확인합니다.

## JLCONE 실장

| 항목 | 검사 결과 |
| --- | --- |
| Top / Bottom SMD | {pcba['top_smd']} / {pcba['bottom_smd']}개 |
| Top / Bottom 페이스트 개구 | {pcba['paste_lands']} / 0개 |
| 고유 LCSC 코드 | {pcba['unique_lcsc']}개 |
| 설계 기준 Basic / Preferred Extended($0) / Paid Extended | 18 / 4 / 8 |
| 공급사 대조 Basic / Preferred Extended / Paid Extended | {catalog['basic']} / {catalog['preferred']} / {catalog['paid']} |
| BOM / CPL 인코딩 | UTF-8, BOM 없음 |
| PCB 핀 연결 및 CPL 기준 방향 대조 | {catalog['net_checks']} / 32개, {catalog['axis_checks']} / 32개 |
| EasyEDA 방향 대조 | {verified} / 32개 |
| Q1·Q2·Q3 (AO3400A, C20917) | Top, SOT-23, 모두 180° |
| J22 서쪽 케이블 입구 | X {rows['J22'][1]} mm, Y {rows['J22'][2]} mm, {rows['J22'][4]}° |

{notice}
U1–U7, Q1–Q3, D1–D20, D_REV1 및 J22를 대상으로 합니다.
D4·D5는 녹색, D6은 적색이며 1번 패드가 캐소드입니다. D17–D20은 A, B, GND 순입니다.
KiCad 기준각에 SOIC는 +270°, SOT-23은 +180°를 적용했습니다. J22는 중심을 동쪽으로 0.25 mm 옮겼습니다.
나머지는 KiCad 각도를 유지했습니다. 외부 라이브러리 대조와 PCB 내부 검사는 별도로 집계합니다.

[공개 목록](../../../scripts/catalog_classes.json)에서 Basic {listed.get('basic',0)}종과 Preferred {listed.get('preferred',0)}종을 확인했습니다.
Extended 표기만 확인한 {listed.get('extended',0)}종과 등급 미확인 {listed.get('unknown',0)}종은 유료 여부를 확정할 수 없습니다.
재고와 실장 비용은 주문 시점 견적에서 확인합니다. [검사 상세](../verification.json)에서 실제 대조 범위를 확인합니다.
Q2·Q3와 R72–R74는 기존 코드를 사용합니다. R34는 C17556에서 C17709로 교체하여 코드 수는 같습니다.

## NRST 2단 비반전 버퍼

J11.14와 TP9의 NRST에 R34(470 kΩ)를 GND로 연결하고 R74(10 kΩ)를 통해 Q2 게이트를 구동합니다.
Q2 드레인은 Q3 게이트에, Q3 드레인은 U1.13에 연결했습니다. 두 소스는 GND입니다.
R72와 R73은 각각 드레인을 COMM_3V3로 당기는 10 kΩ 저항입니다. PCB에서 네 신호의 전체 패드 목록을 검사했습니다.

| 조건 | Q2 게이트 | NRST_INV_n | NRST_BUF (U1.13) | PB2와 RUN이 HIGH일 때 U2 |
| --- | ---: | ---: | ---: | --- |
| 정상, 55 kΩ 풀업 | {dc['run']['q2_gate_v']:.3f} V | 0 V | 3.3 V | 활성 |
| 리셋 유지 | 0 V | 3.3 V | 0 V | Hi-Z |
| J11.14 단선 후 방전, +100 nA | {dc['open']['q2_gate_v']:.3f} V | 3.3 V | 0 V | Hi-Z |

3.3 V, 공칭 저항, 이상적인 스위치의 정상상태 계산입니다. 풀업 25–55 kΩ에서 정상 게이트 전압은
{dc['run']['q2_gate_v']:.3f}–{results['nrst']['run_gate_max_v']:.3f} V입니다. 단선 시 ±100 nA만 가정하면 TP9는 ±47 mV, R74를 포함한 게이트는 ±48 mV입니다.
[AO3400A](https://www.aosmd.com/sites/default/files/res/datasheets/AO3400A.pdf#page=2)의 0.65 V 최소 문턱은 250 µA 기준이며, 게이트 누설 시험 조건은 25 °C, VDS 0 V, VGS ±12 V입니다.
단선 직후의 전하, 온도와 표면 누설은 별도입니다. U1.13은 이제 Q3와 R73이 구동합니다.
실제 전원 순서, 단선·리셋 시 [U1](https://www.ti.com/lit/ds/symlink/sn74lvc10a.pdf#page=4)의 입력 전이와 TP6 및 버스 차단 시간은 실측해야 합니다.

## 드릴 및 별도 조립

두 ZIP의 Excellon 가공 좌표와 공구 지름을 원본 PCB와 대조했습니다.

| 구분 | 지름 (mm) | 수량 |
| --- | ---: | ---: |
{drills}

- J1은 12 V용 XH-2P입니다. J2는 무전압 접점용 **RUN ONLY XH-3P**(SMW250-03)이며 1번은 RUN_SEND, 2번은 NC, 3번은 EXT_INTLK_RET입니다. J2.3에서 D7 캐소드까지 F.Cu 직선은 {results['j2_d7_mm']:.3f} mm이고 비아는 없습니다.
- J1·J2·J7–J10·J15·J24의 SMW250 25개 홀과 J11·J12의 Morpho 76개 홀은 Ø1.05 mm입니다. PS1·PS2의 6개 홀은 Ø0.90 mm입니다.
- J13·J14의 간격은 20.32 mm입니다. J16에는 2.54 mm 1×9 암소켓을 장착합니다. BMI088V1.0을 SPI로 설정하고 VCC를 서쪽 사각 패드 1, INT3을 동쪽 패드 9에 맞춥니다.
- J23은 PH-3P이며 가운데 핀을 비웁니다. J25는 PH-2P입니다. U4–U7과 R35–R39는 Top 실장품입니다.
- 남은구매BOM CSV는 원본 그대로 해시를 기록했습니다. L3의 수동 조립 품목은 [4채널 BOM](../../bom-4ch.csv)과 대조합니다.
"""


def verify_hashes(folder):
    lines = (folder/'SHA256SUMS.txt').read_text('utf-8').splitlines()
    check(lines,'empty SHA256 manifest')
    if folder.name=='pcba-stage3':
        check(len(lines)==5 and {line.split('  ',1)[1] for line in lines}=={
            PURCHASE,'jlcpcb-bom-stage3.csv','jlcpcb-cpl-stage3.csv','pcba_stage3_audit.md',
            NAME+'-gerber-drill-stage3.zip'}, 'Stage 3 SHA256 member set')
    for line in lines:
        digest, name = line.split('  ',1)
        check(sha(folder/name)==digest, f'SHA256 mismatch {name}')
    print(f'SHA256: {len(lines)} verified in {folder.name}',flush=True)


def fab_readme(results):
    width,height = results['outline_mm']
    closest = ' / '.join(results['closest_pair'])
    gap = results['minimum_module_gap_mm']
    return f"""<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# HyperNova Nucleo Carrier Lite Rev L3 제조 자료

2026-12-13 · KiCad 10.0.6에서 생성한 {width:g} × {height:g} mm, 두께 1.60 mm의 4층 FR-4 기판입니다.
발주 전에 [STATUS.md](../../STATUS.md)와 [Stage 3 검사 결과](pcba-stage3/pcba_stage3_audit.md)에서 부품 방향 대조 범위와 실측 항목을 확인합니다.

| 파일 | 용도 |
| --- | --- |
| `nucleo-carrier-lite-gerber-drill.zip` | Gerber 11개, Job 1개, PTH 및 NPTH 드릴 2개와 드릴맵 2개입니다. |
| `check-1to1-print.pdf` | 실제 크기(100%)로 출력합니다. Morpho 소켓 중심 간격 60.96 mm로 인쇄 배율을 확인합니다. |
| `render-top.png`, `render-bottom.png`, `render-iso.png` | 2000 × 1600 px 출력입니다. 모듈 외곽은 소켓 좌표를 기준으로 별도로 검증했습니다. |
| `verification.json` | 기판 형상, 이격 거리, 실크 및 배선 검사 결과입니다. |
| `SHA256SUMS.txt` | ZIP, PDF, PNG, 이 문서, 원본 PCB 및 회로도, ERC·DRC 보고서의 SHA-256입니다. |

JLCONE의 4층 표준 JLC04161H-7628 적층과 녹색 솔더 마스크를 선택합니다. 외층은 F.Cu/B.Cu이고 In1.Cu는
분할 전원층, In2.Cu는 GND층입니다. R7과 같은 CAD 유전체 중심 두께는 0.180/1.115/0.180 mm이고
내층 동박은 0.0175 mm입니다. 제조사 공개값은 각각 0.2104/1.065/0.2104 mm와 0.0152 mm입니다.
발주 시 적층 코드로 지정합니다. 제어 임피던스의 실측 결과는 없습니다. [JLCPCB 적층 표](https://jlcpcb.com/impedance)

ZIP 최상위에 드릴 원본과 Gerber를 모두 포함합니다.
드릴맵은 참고 도면입니다. 가공 드릴은 각각의 `.drl` 파일입니다.

KiCad 전체 심각도 ERC는 오류·경고 0건, DRC는 위반·미연결·회로도 불일치 각각 0건입니다.
3D 그림은 소켓 실장 상태를 보여주며 탈착식 모듈은 별도로 확인합니다. F1은 공칭 외형을 사용한 단순 모델입니다.
{results['module_count']}개 플러그인 모듈의 최소 도면 간격은 {gap:.3f} mm이며 해당 쌍은 {closest}입니다.
양면 로고의 Gerber 잉크 경계와 4개 M3 와셔 구역(Ø8.0 mm)을 확인했습니다.
H2에서 J7의 2번 핀 중심에 가정한 11 × 11 mm 결합 외형까지 {results['washer_housing_mm']['H2_J7']['plug']:.3f} mm입니다.
H3에서 J15와 J23의 F.Fab 외곽까지 각각 {results['washer_housing_mm']['H3_J15']['fab']:.3f} mm와 {results['washer_housing_mm']['H3_J23']['fab']:.3f} mm입니다.
J16의 26 × 5 mm 모듈과 동쪽 2 mm 스위치를 포함한 외곽에서 J19의 F.Fab 본체까지 {results['bmi088_switch_j19_mm']:.3f} mm입니다.
PS1과 Nucleo 사이는 {results['ps1_nucleo_mm']:.3f} mm입니다. [Murata OKI-78SR](https://www.murata.com/-/media/webrenewal/products/power/datasheet/oki-78sr.ashx?cvid=20200224052008000000&la=en-us#page=15) 수직형의 KiCad 10 F.Fab 외곽(10.414 × 8.636 mm)을 적용했습니다.
결합 플러그와 대체 모듈의 실물 치수 및 공차는 별도 확인이 필요합니다.
상단 로고는 Nucleo를 장착하기 전에 확인합니다.
J7–J10의 F.Fab 하우징 사이 최소 간격은 {results['rs485_housing_gap_mm']:.3f} mm입니다.
배선, 비아, 커넥터 본체의 기판 가장자리 최소 간격은 각각 {results['track_edge_mm']:.3f} mm,
{results['via_edge_mm']:.3f} mm, {results['connector_edge_mm']:.3f} mm입니다.
드릴과 SMD 패드 사이의 최소 간격은 {results['minimum_drill_smd_mm']:.3f} mm입니다.
동박 및 SMD 본체의 기판 가장자리 최소 간격은 각각 {results['copper_edge_mm']:.3f} mm,
{results['smd_body_edge_mm']:.3f} mm입니다. 실장용 좌하단 원점 파일은 [Stage 3](pcba-stage3/pcba_stage3_audit.md)를 참조하세요.
수령한 기판과 실장품의 대조, 전원 및 차단 시간 측정 결과는 STATUS.md에서 확인합니다.
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--preview', action='store_true', help='write preliminary renders and 1:1 plot only')
    parser.add_argument('--mechanical-only', action='store_true', help='check PCB geometry without a DRC run or package')
    args = parser.parse_args()
    check(not (args.preview and args.mechanical_only), 'choose one mode')
    check(BOARD.is_file(),'Lite PCB has not been generated')
    version = subprocess.check_output([CLI,'version'],text=True).strip()
    check(version=='10.0.6',f'expected KiCad 10.0.6, got {version}')
    destination = KICAD/'fab'
    purchase = destination/'pcba-stage3'/PURCHASE
    with tempfile.TemporaryDirectory(dir=ROOT,prefix='.plot-') as temp:
        work = Path(temp)
        output = work/'fab'
        output.mkdir()
        if args.mechanical_only:
            print(json.dumps(mechanical(work),indent=2))
            return
        if not args.preview:
            purchase_sha = sha(purchase)
            gate_reports()
        sources = {p:sha(p) for p in (BOARD,SCH,KICAD/'erc.json',KICAD/'drc.json') if p.is_file()}
        if args.preview:
            check(not (destination/(NAME+'-gerber-drill.zip')).exists(),
                  'existing fabrication ZIP: run complete build to refresh it together with its previews')
            previews(output)
            (output/'README.md').write_text(
                '<!-- SPDX-License-Identifier: CC-BY-4.0 -->\n\n# Rev L3 CAD 검토용 출력\n\n'
                '제조 승인 보류 상태입니다. DRC·ERC·기구 검사 및 설계 검토 결과는 '
                '[STATUS.md](../../STATUS.md)에서 확인합니다. PDF 인쇄 시 실제 크기(100%)를 선택합니다.\n',
                encoding='utf-8')
        else:
            results = mechanical(work)
            board = parse_sexpr(BOARD.read_text('utf-8'))
            results['drills_mm'], results['washer_copper_free_mm'] = make_zip(
                work,output/(NAME+'-gerber-drill.zip'),board)
            assembly = stage3(work,output,board,results)
            print(json.dumps(results,indent=2), flush=True)
            (output/'verification.json').write_text(json.dumps(results,indent=2)+'\n',encoding='utf-8')
            previews(output)
            (output/'README.md').write_text(fab_readme(results),encoding='utf-8')
            # Read the manual sheet in place. Never stage or replace it, even for a fresh build.
            check(sha(purchase)==purchase_sha, 'manual purchase BOM changed during export')
            entries = [f'{sha(f)}  {f.name}' for f in sorted([*assembly.iterdir(),purchase],key=lambda p:p.name)]
            (assembly/'SHA256SUMS.txt').write_text('\n'.join(entries)+'\n',encoding='utf-8')
        hashes = [f'{sha(f)}  {f.name}' for f in sorted(output.iterdir()) if f.is_file()]
        for f,digest in sources.items():
            check(sha(f)==digest, f'{f.name} changed during the export; repeat the export')
            hashes.append(f'{digest}  ../{f.name}')
        (output/'SHA256SUMS.txt').write_text('\n'.join(hashes)+'\n',encoding='ascii')
        destination.mkdir(exist_ok=True)
        for f in output.rglob('*'):
            if f.is_file():
                target = destination/f.relative_to(output)
                check(target!=purchase,'refusing to replace manual purchase BOM')
                target.parent.mkdir(exist_ok=True)
                f.replace(target)
        verify_hashes(destination)
        if not args.preview:
            check(sha(purchase)==purchase_sha,'manual purchase BOM changed')
            verify_hashes(destination/assembly.name)


if __name__=='__main__':
    main()
