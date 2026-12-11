#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Verify the populated carrier and export its bare-board package with KiCad 10.0.6."""
import argparse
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
from check_a02_clearance import (
    TOKEN, arc_edges, box, children, disk, field, pad_geometry, parse_sexpr,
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
    for i in range(3, 7):
        ref = f'J{i}'
        p = pins(ref)
        axis = basis(ref, '1', '5', 10.16) / 1j
        for n, offset in ((6, 7.62), (7, 5.08), (8, 2.54)):
            check(abs(p[str(n)]-p['1']-axis*complex(19.05,offset)) < 0.001, f'{ref}.{n} socket')
        result[ref] = envelope(p['1'], axis, (-3.05, -9.4, 20.85, 19.6))
    p = pins('J13')
    axis = basis('J13', '1', '4', 7.62) / 1j
    for n in range(1, 5):
        check(abs(pins('J14')[str(5-n)]-p[str(n)]-20.32*axis) < 0.001, f'FA249 row at {n}')
    result['FA249'] = envelope(p['1'], axis, (-1.34,-1.19,21.66,8.81))
    p = pins('J16')
    axis = basis('J16', '1', '8', 17.78)
    for n in range(1,17):
        row, idx = (0,n-1) if n<=7 else (17.78,n-8)
        check(abs(p[str(n)]-p['1']-axis*complex(row,idx*1.27)) < 0.001, f'J16.{n} socket')
    result['BMI088'] = envelope(p['1'], axis, (-2.65,-2.05,20.45,13.05))
    for ref in ('PS1','PS2'):
        p = pins(ref)
        axis = basis(ref, '1', '3', 5.08)
        check(abs(p['2']-p['1']-axis*2.54) < 0.001, f'{ref} center pin')
        result[ref] = envelope(p['1'], axis, (-4.96,-7.50,10.04,5.75))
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


def mechanical(work):
    src = BOARD.read_text('utf-8')
    board = parse_sexpr(src)
    check(len(list(children(board,'footprint')))>0, 'empty PCB')
    fps = {next(p[2] for p in children(fp,'property') if p[1]=='Reference'):fp
           for fp in children(board,'footprint')}
    check(len(fps)==len(list(children(board,'footprint'))), 'duplicate reference')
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
    expected_zones = {c:({'E5V','MCU_3V3','COMM_3V3','GND'} if c=='In1.Cu' else {'GND'}) for c in COPPER}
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
    check(width<=155.001 and height<=120.001,'maximum board dimensions')
    tp_nets = ('GND','VIN12_PROT','E5V','COMM_3V3','MCU_3V3','OE_DE_n')
    for idx,net in enumerate(tp_nets,1):
        fp = fps[f'TP{idx}']
        p, = children(fp,'pad')
        at = located(fp)(xy(field(p,'at')))
        check(field(p,'net')[-1]==net,f'TP{idx} net')
        check(0 < Y+height-at.imag < 12, f'TP{idx} bottom edge distance')
    env = modules(fps)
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
    copper = {s:[] for s in ('F.Cu','B.Cu')}
    for fp in fps.values():
        for p in children(fp,'pad'):
            layers = field(p,'layers')
            for side, shapes in copper.items():
                if side in layers or '*.Cu' in layers or 'F&B.Cu' in layers:
                    shapes.extend(pad_geometry(p,located(fp),side))
    vias = [disk(xy(field(v,'at')),float(field(v,'size')[0])/2) for v in children(board,'via')]
    for side,logo in logos.items():
        front = side.startswith('F')
        obstacles = list(env.values()) + copper[('F' if front else 'B')+'.Cu'] + vias
        check(union_distance([logo],obstacles)[0]>0.001,f'{side} branding rectangle overlaps module, via or pad')
    zones = list(children(board,'zone'))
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
            if body.inside_core(center) and min(abs(e.nearest(center)-center) for e in body.edges)>=3.499:
                matching.update(field(z,'layers',field(z,'layer',[])))
        check(set(COPPER)<=matching,f'{ref} Ø7 all-layer copper exclusion')
        washer = disk(center,3.5)
        for other,fp2 in fps.items():
            if other!=ref:
                for p2 in children(fp2,'pad'):
                    check(union_distance([washer],pad_geometry(p2,located(fp2),'F.Cu'))[0]>0.001,
                          f'{ref} washer on {other} pad')
    return {'outline_mm':[width,height],'minimum_module_gap_mm':round(closest[0],3),
            'closest_pair':list(closest[1:]),'module_count':len(env),
            'logo_bounds_mm':{s:[round(v,4) for v in shape.bounds] for s,shape in logos.items()},
            '0402_footprints':0,'back_footprints':0,'washer_keepouts':4}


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
    # Preserve the CLI's 1:1 vector scale and center the result on A4.
    cli('pcb','export','pdf','--mode-single','--scale','1','--black-and-white',
        '--no-property-popups','--drill-shape-opt','2','--sketch-pads-on-fab-layers',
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


def make_zip(work, target):
    gerbers = work/'manufacture'
    gerbers.mkdir()
    cli('pcb','export','gerbers','--subtract-soldermask','--disable-aperture-macros','--check-zones',
        '-l',','.join(LAYERS),'-o',gerbers,BOARD)
    cli('pcb','export','drill','--excellon-separate-th','--generate-map','--map-format','gerberx2',
        '-o',gerbers,BOARD)
    expected = {
        'F_Cu.gtl','In1_Cu.g1','In2_Cu.g2','B_Cu.gbl',
        'F_Mask.gts','B_Mask.gbs','F_Silkscreen.gto','B_Silkscreen.gbo','F_Paste.gtp','B_Paste.gbp',
        'Edge_Cuts.gm1','job.gbrjob','PTH.drl','NPTH.drl','PTH-drl_map.gbr','NPTH-drl_map.gbr',
    }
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
                check(job['GeneralSpecs']['LayerNumber']==4,'Gerber job copper layers')
            else:
                check(b'M02*' in data[-100:],'incomplete Gerber data')
            info = zipfile.ZipInfo(f.name, date_time=(1980,1,1,0,0,0))
            archive.writestr(info,data,compress_type=zipfile.ZIP_DEFLATED,compresslevel=9)
    with zipfile.ZipFile(target) as archive:
        check(len(archive.infolist())==16 and archive.testzip() is None,'ZIP integrity')


def sha(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream,'sha256').hexdigest()


def fab_readme(results):
    width,height = results['outline_mm']
    closest = ' / '.join(results['closest_pair'])
    gap = results['minimum_module_gap_mm']
    status_file = ROOT / 'STATUS.md'
    status = status_file.read_text('utf-8') if status_file.exists() else ''
    release = ('**ENGINEERING HOLD · 제조 발주 보류.** [STATUS.md](../../STATUS.md)의 전기적 제한을 확인합니다.'
               if 'engineering hold' in status.lower() else '발주 승인 상태는 [STATUS.md](../../STATUS.md)에서 확인합니다.')
    return f"""<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# HyperNova Nucleo Carrier Lite Rev L1 제조 자료

KiCad 10.0.6에서 생성한 {width:g} × {height:g} mm, 두께 1.60 mm의 4층 FR-4 기판입니다.
{release}

| 파일 | 용도 |
| --- | --- |
| `nucleo-carrier-lite-gerber-drill.zip` | Gerber 11개, Job 1개, PTH 및 NPTH 드릴 2개와 드릴맵 2개입니다. |
| `check-1to1-print.pdf` | 실제 크기(100%)로 출력합니다. Morpho 소켓 중심 간격 60.96 mm로 인쇄 배율을 확인합니다. |
| `render-top.png`, `render-bottom.png`, `render-iso.png` | 2000 × 1600 px 출력입니다. 모듈 외곽은 소켓 좌표를 기준으로 별도로 검증했습니다. |
| `SHA256SUMS.txt` | ZIP, PDF, PNG, 이 문서, 원본 PCB 및 회로도, ERC·DRC 보고서의 SHA-256입니다. |

JLCONE의 4층 표준 JLC04161H-7628 적층을 선택합니다. 외층은 F.Cu/B.Cu이고 In1.Cu는
분할 전원층, In2.Cu는 GND층입니다. R7과 같은 CAD 유전체 중심 두께는 0.180/1.115/0.180 mm이고
내층 동박은 0.0175 mm입니다. 제조사 공개값은 각각 0.2104/1.065/0.2104 mm와 0.0152 mm입니다.
발주 시 적층 코드로 지정합니다. 제어 임피던스의 실측 결과는 없습니다. [JLCPCB 적층 표](https://jlcpcb.com/impedance)

ZIP 최상위에 드릴 원본과 Gerber를 모두 포함합니다.
드릴맵은 참고 도면입니다. 가공 드릴은 각각의 `.drl` 파일입니다.

KiCad 전체 심각도 ERC는 오류·경고 0건, DRC는 위반·미연결·회로도 불일치 각각 0건입니다.
3D 그림은 소켓 실장 상태를 보여주며 탈착식 모듈은 별도로 확인합니다. F1은 공칭 외형을 사용한 단순 모델입니다.
9개 플러그인 모듈의 최소 도면 간격은 {gap:.3f} mm이며 해당 쌍은 {closest}입니다.
양면 로고의 실제 Gerber 잉크 경계 및 4개 M3 와셔 구역을 PCB 기하로 확인했습니다.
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
    with tempfile.TemporaryDirectory(dir=ROOT,prefix='.plot-') as temp:
        work = Path(temp)
        output = work/'fab'
        output.mkdir()
        if args.mechanical_only:
            print(json.dumps(mechanical(work),indent=2))
            return
        if not args.preview:
            gate_reports()
        sources = {p:sha(p) for p in (BOARD,SCH,KICAD/'erc.json',KICAD/'drc.json') if p.is_file()}
        if args.preview:
            check(not (destination/(NAME+'-gerber-drill.zip')).exists(),
                  'existing fabrication ZIP: run complete build to refresh it together with its previews')
            previews(output)
            (output/'README.md').write_text(
                '<!-- SPDX-License-Identifier: CC-BY-4.0 -->\n\n# Rev L1 CAD 검토용 출력\n\n'
                '제조 승인 보류 상태입니다. DRC·ERC·기구 검사 및 설계 검토 결과는 '
                '[STATUS.md](../../STATUS.md)에서 확인합니다. PDF 인쇄 시 실제 크기(100%)를 선택합니다.\n',
                encoding='utf-8')
        else:
            results = mechanical(work)
            print(json.dumps(results,indent=2), flush=True)
            make_zip(work, output/(NAME+'-gerber-drill.zip'))
            previews(output)
            (output/'README.md').write_text(fab_readme(results),encoding='utf-8')
        hashes = [f'{sha(f)}  {f.name}' for f in sorted(output.iterdir())]
        for f,digest in sources.items():
            check(sha(f)==digest, f'{f.name} changed during the export; repeat the export')
            hashes.append(f'{digest}  ../{f.name}')
        (output/'SHA256SUMS.txt').write_text('\n'.join(hashes)+'\n',encoding='ascii')
        destination.mkdir(exist_ok=True)
        for f in output.iterdir():
            f.replace(destination/f.name)


if __name__=='__main__':
    main()
