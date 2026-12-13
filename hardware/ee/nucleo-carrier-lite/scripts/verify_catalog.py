#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Check Stage 3 against numbered KiCad and EasyEDA pads in mm, +Y down.

Run with --live to query the public libraries directly. --refresh writes only
the extracted catalog measurements after a successful check. The default CLI
requires this evidence. Offline fab generation still checks layout, pin nets,
SKU, rotation, midpoint, side and CSV encoding and reports any missing evidence.
"""
import argparse
from collections import Counter
import csv
from datetime import date
from hashlib import sha256
import io
import json
from pathlib import Path
import re
import sys
from urllib.request import Request, urlopen

sys.dont_write_bytecode = True
from check_a02_clearance import children, field, number, parse_sexpr, rotation, xy


KICAD = Path(__file__).resolve().parents[1] / 'kicad'
STAGE = KICAD / 'fab' / 'pcba-stage3'
CACHE = Path(__file__).with_name('catalog_pads.json')
PRODUCT = 'https://easyeda.com/api/products/{}/components?version=6.4.19.5'
JLC = ('https://jlcpcb.com/api/overseas-pcb-order/v1/'
       'shoppingCart/smtGood/selectSmtComponentList/v2')
POLARIZED = {'Q1', 'Q2', 'Q3', 'D_REV1', 'J22', *(f'D{i}' for i in range(1, 21)),
             *(f'U{i}' for i in range(1, 8))}


def require(condition, description):
    if not condition:
        raise ValueError(description)


def retrieve(url, payload=None):
    """Read only public catalog information. No board files are transmitted."""
    request = Request(url, data=json.dumps(payload).encode() if payload else None,
                      headers={'Accept': 'application/json', 'Content-Type': 'application/json',
                               'User-Agent': 'CarrierLite-CatalogAudit/1.0'})
    try:
        with urlopen(request, timeout=20) as response:
            return json.load(response)
    except (OSError, json.JSONDecodeError) as error:
        raise ValueError(f'catalog request failed for {url}: {error}') from error


def easyeda(code):
    result = retrieve(PRODUCT.format(code))['result']
    require(result['lcsc']['number'] == code, f'EasyEDA product mismatch {code}')
    package = result['packageDetail']

    def data(node):
        value = node['dataStr']
        return json.loads(value) if isinstance(value, str) else value

    symbol = data(result)
    drawing = data(package)
    origin = drawing['head']
    pads = []
    for item in drawing['shape']:
        if not item.startswith('PAD~'):
            continue
        values = item.split('~')
        require(values[6] == '1', f'{code} unexpected EasyEDA pad layer')
        # EasyEDA Standard units are 10 mil, with origin at head.x/head.y.
        x = (number(values[2]) - number(origin['x'])) * .254
        y = (number(values[3]) - number(origin['y'])) * .254
        pads.append([values[8], round(x, 5), round(y, 5)])
    require(len(pads) >= 2, f'{code} missing EasyEDA pads')
    pin_names = {}
    for item in symbol['shape']:
        if item.startswith('P~'):
            fields = item.split('^^')
            pin_names[fields[4].split('~')[4]] = fields[3].split('~')[4]
    return {'mpn': result['title'], 'package': package['title'],
            'uuid': package['uuid'], 'pins': pin_names, 'pads': pads}


def classes(codes):
    """Read JLC's parts search results, including its separate Preferred flag."""
    def search(code, **filters):
        page = retrieve(JLC, {'keyword': code, 'currentPage': 1, 'pageSize': 20,
                              'componentAttributes': [], **filters})
        result = page['data']['componentPageInfo']
        require(not result.get('hasNextPage'), f'{code} JLC results truncated')
        return [item for item in result['list'] if item['componentCode'] == code]

    tiers = {}
    for code in sorted(codes):
        part, = search(code)
        category = part['componentLibraryType']
        require(category in ('base', 'expand'), f'{code} unknown JLC class {category}')
        if category == 'base':
            tiers[code] = 'basic'
        else:
            preferred = search(code, componentLibraryType='expand', preferredComponentFlag=True)
            tiers[code] = 'preferred' if preferred else 'paid'
    return tiers


def snapshot(codes):
    products = {code: easyeda(code) for code in sorted(codes)}
    return {'license': 'Apache-2.0', 'as_of': date.today().isoformat(),
            'source': PRODUCT, 'class_source': JLC,
            'parts': products, 'classes': classes(codes)}


def properties(fp):
    return {p[1]: p[2] for p in children(fp, 'property')}


def placement(fp):
    """Apply a design convention, checked separately against catalog geometry."""
    ref = properties(fp)['Reference']
    at = field(fp, 'at')
    angle = number(at[2]) if len(at) > 2 else 0
    midpoint = xy(at)
    if ref == 'J22':
        # Midpoint of the two rows of pad centers, including shell anchors.
        midpoint -= .25j * rotation(at)
    if ref.startswith('U'):
        angle += 270
    elif fp[1] == 'Package_TO_SOT_SMD:SOT-23':
        angle += 180
    return midpoint, angle % 360


def pinout():
    """Independent numbered pad-to-net assignments including cathode on pad 1."""
    fixed = {
        'U1': 'MCU_TX_EN EXT_INTLK_RET GND GND GND - GND - GND GND GND OE_DE_n NRST_BUF COMM_3V3',
        'U2': ('OE_DE_n MCU_DE1 DI4 MCU_DE2 DI3 MCU_DE3 DI2 MCU_DE4 DI1 GND '
               'MCU_TX1 DE4 MCU_TX2 DE3 MCU_TX3 DE2 MCU_TX4 DE1 OE_DE_n COMM_3V3'),
        'U3': 'GND RO1 MCU_RX1 GND RO2 MCU_RX2 GND MCU_RX3 RO3 GND MCU_RX4 RO4 GND MCU_3V3',
        'D1': 'VIN12_FUSED GND',  # bidirectional, no cathode stripe
        'D2': 'E5V GND', 'D3': 'COMM_3V3 GND',
        'D4': 'GND LED_CAN_A', 'D5': 'GND LED_RUN_A', 'D6': 'GND LED_FAULT_A',
        'D7': 'EXT_INTLK_RET GND', 'D_REV1': 'VIN12_PROT VIN12_FUSED',
        'Q2': 'NRST_GATE GND NRST_INV_n', 'Q3': 'NRST_INV_n GND NRST_BUF',
        'Q1': 'BUZZ_GATE GND BUZZ_SW', 'J22': 'SYNC_IN GND - -',
    }
    for i, signal in enumerate(('LIDAR_SYNC_MCU', 'DOCK_PRESENT', 'CHG_ACTIVE',
                                'CHG_HEALTHY', 'ESTOP_SENSE'), 8):
        fixed[f'D{i}'] = f'GND MCU_3V3 {signal}'
    # MaxLinear SP3485 table 1 and Hongjiacheng SM712, electrical characteristics.
    for i in range(1, 5):
        bus = f'RS485_A{i} RS485_B{i}'
        fixed[f'U{i+3}'] = f'RO{i} DE{i} DE{i} DI{i} GND {bus} COMM_3V3'
        fixed[f'D{i+12}'] = f'BIAS_A{i} COMM_3V3'
        fixed[f'D{i+16}'] = f'{bus} GND'
    return {ref: {str(i): n for i, n in enumerate(nets.split(), 1)}
            for ref, nets in fixed.items()}


def check_nets(ref, pads, expected):
    nets = {}
    for pad in pads:
        net = field(pad, 'net')[0]
        if ref == 'J22' and pad[1] == 'MP':
            require(net == 'GND', 'J22 shell pad')
            continue
        nets[pad[1]] = '-' if net.startswith('unconnected-') else net
    require(nets == expected, f'{ref} unexpected pinout {nets}')


def check_axes(ref, fp, pads, midpoint, angle):
    """Undo the actual CPL transform and check the proposed zero-view axes.

    This catches a rotated/mirrored land pattern independently of placement().
    These conventions alone do not verify the vendor's zero orientation.
    """
    at = field(fp, 'at')
    zero = [(pad[1], (xy(at) + rotation(at) * xy(field(pad, 'at')) - midpoint)
             / rotation([0, 0, angle])) for pad in pads]
    points = [z for _, z in zero]
    # Align the midpoint of the extreme pad centers, not the centroid of an
    # asymmetric pad set. This matters for the third SOT-23 leg and J22 shell.
    for axis in ([z.real for z in points], [z.imag for z in points]):
        require(abs(max(axis) + min(axis)) < .0002, f'{ref} off-center CPL')
    keyed = dict(zero)
    first, second = keyed['1'], keyed['2']
    if ref == 'J22':
        correct = first.real < 0 and first.imag < 0 and second.real > first.real and all(
            z.imag > 0 if k == 'MP' else z.imag < 0 for k, z in zero)
        correct = correct and sum(k == 'MP' for k, _ in zero) == 2
    elif ref.startswith('U'):
        correct = first.real < 0 and first.imag > 0 and second.real > first.real
    elif len(pads) == 3:
        correct = first.real > 0 and first.imag > 0 and second.imag < 0 and keyed['3'].real < 0
    else:
        correct = first.real < 0 and second.real > 0 and abs(first.imag - second.imag) < .0002
    require(correct, f'{ref} unexpected zero orientation {zero}')


def catalog_positions(ref, part):
    """Translate EasyEDA pad IDs to KiCad numbers and preserve absolute zero."""
    pads = []
    for identifier, x, y in part['pads']:
        label = identifier.upper()
        if ref == 'J22' and label not in {'1', '2', '3', '4'}:
            label = 'MP'
        elif ref.startswith('D') and ref != 'D1' and len(part['pads']) == 2:
            # Some library diodes use A/K, others numeric IDs with a symbol name.
            pin = part['pins'].get(identifier, identifier).upper()
            if pin in ('K', 'C', 'CATHODE', '-') or label in ('K', 'C', '-'):
                label = '1'
            elif pin in ('A', 'ANODE', '+') or label in ('A', '+'):
                label = '2'
            else:
                raise ValueError(f'{ref} unresolved EasyEDA diode polarity {identifier}/{pin}')
        pads.append((label, complex(number(x), number(y))))
    return pads


def check_geometry(ref, fp, pads, midpoint, angle, part):
    """Map every actual catalog pad onto the corresponding PCB land."""
    at = field(fp, 'at')
    lands = [(p[1], xy(at) + rotation(at) * xy(field(p, 'at'))) for p in pads]
    model = catalog_positions(ref, part)
    require(Counter(k for k, _ in model) == Counter(k for k, _ in lands),
            f'{ref} catalog pad numbering {model}')
    residuals = []
    used = set()
    for key, point in model:
        target = midpoint + rotation([0, 0, angle]) * point
        error, index = min((abs(point - target), i) for i, (_, point) in enumerate(lands))
        require(index not in used and error <= .5 and
                (lands[index][0] == key or ref.startswith(('C', 'R', 'F')) or ref == 'D1'),
                f'{ref} EasyEDA pad {key} does not land on the intended PCB pad, {error:.3f} mm')
        used.add(index)
        residuals.append(error)
    return round(max(residuals), 5)


def rows(path):
    path = Path(path)
    data = path.read_bytes()
    require(not data.startswith(b'\xef\xbb\xbf'), f'{path.name} UTF-8 BOM')
    return list(csv.DictReader(io.StringIO(data.decode('utf-8'), newline='')))


def listed_classes(codes):
    """Published product listings are independent of live assembly pricing."""
    listings = json.loads(CACHE.with_name('catalog_classes.json').read_text('utf-8'))['listings']
    return dict(Counter(listings.get(code, ['unknown'])[0] for code in sorted(codes)))


def audit(board_path, bom_path, cpl_path, *, live=False, refresh=False):
    board = parse_sexpr(Path(board_path).read_text('utf-8'))
    origin = xy(field(field(board, 'setup'), 'aux_axis_origin'))
    bom = {}
    for row in rows(bom_path):
        code = row['LCSC Part #']
        require(re.fullmatch(r'C[0-9]+', code), f'unexpected SKU {code}')
        for ref in row['Designator'].split(','):
            require(ref not in bom, f'duplicate BOM {ref}')
            bom[ref] = code
    records = rows(cpl_path)
    cpl = {row['Designator']: row for row in records}
    require(len(cpl) == len(records) and set(cpl) == set(bom), 'CPL vs BOM references')
    codes = set(bom.values())
    if live or refresh:
        source = snapshot(codes)
    else:
        source = json.loads(CACHE.read_bytes()) if CACHE.exists() else {}
    if source:
        require(set(source['parts']) == set(source['classes']) == codes,
                'EasyEDA / JLC SKU set does not match fabrication BOM')
        require(set(source['classes'].values()) <= {'basic', 'preferred', 'paid'},
                'invalid catalog part class')
    pin_map = pinout()
    seen = set()
    errors = {}
    for fp in children(board, 'footprint'):
        props = properties(fp)
        ref = props['Reference']
        pads = [pad for pad in children(fp, 'pad') if pad[2] == 'smd']
        if not pads:
            continue
        if ref.startswith('TP') and fp[1].startswith('TestPoint:'):
            require(len(pads) == 1 and 'F.Cu' in field(pads[0], 'layers') and
                    not any(layer.endswith('.Paste') for layer in field(pads[0], 'layers')),
                    f'{ref} paste on test pad or bottom test point')
            continue
        require(field(fp, 'layer') == ['F.Cu'] and all(
            'F.Paste' in field(p, 'layers') and 'B.Paste' not in field(p, 'layers')
            for p in pads), f'{ref} unexpected SMD layer')
        require(ref not in seen and ref in cpl and props['LCSC'] == bom[ref],
                f'{ref} PCB vs CPL or SKU')
        seen.add(ref)
        row = cpl[ref]
        angle = number(row['Rotation'])
        center = origin + complex(number(row['Mid X']), -number(row['Mid Y']))
        expected, orientation = placement(fp)
        require(row['Layer'] == 'Top' and abs(expected - center) <= .00008 and
                angle == orientation, f'{ref} incorrect placement {row}')
        if ref in POLARIZED:
            check_nets(ref, pads, pin_map[ref])
            check_axes(ref, fp, pads, center, angle)
        if ref == 'J22':
            require(angle == 270 and abs(center - xy(field(fp, 'at')) - .25) < .00008,
                    'J22 must face west with +0.25 mm center correction')
        if source:
            errors[ref] = check_geometry(ref, fp, pads, center, angle,
                                         source['parts'][bom[ref]])
    require(seen == set(cpl) and POLARIZED <= seen, 'SMD or polarized reference coverage')
    if refresh:
        CACHE.write_text(json.dumps(source, indent=2, sort_keys=True) + '\n',
                         encoding='utf-8', newline='\n')
    tiers = Counter(source.get('classes', {}).values())
    return {
        **{tier: tiers[tier] if source else 'unverified' for tier in ('basic', 'preferred', 'paid')},
        'catalog_status': 'PASS' if source else 'HOLD - EasyEDA footprint evidence missing',
        'as_of': source.get('as_of'), 'top': len(seen), 'bottom': 0,
        'listed': listed_classes(codes),
        'net_checks': len(POLARIZED), 'axis_checks': len(POLARIZED),
        'verified_polarized': len(POLARIZED & errors.keys()),
        'verified_placements': len(errors), 'largest_pad_delta_mm': max(errors.values(), default=None),
        'catalog_sha256': sha256(CACHE.read_bytes()).hexdigest() if source and not live else None,
    }


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--live', action='store_true', help='recheck against current catalog')
    group.add_argument('--refresh', action='store_true', help='update local evidence on success')
    args = parser.parse_args()
    try:
        report = audit(KICAD / 'nucleo-carrier-lite.kicad_pcb',
                       STAGE / 'jlcpcb-bom-stage3.csv', STAGE / 'jlcpcb-cpl-stage3.csv',
                       live=args.live, refresh=args.refresh)
    except (ValueError, OSError, KeyError, TypeError, IndexError) as error:
        raise SystemExit(f'Ordering hold. Catalog verification failed: {error}') from error
    print(json.dumps(report, indent=2))
    if report['catalog_status'] != 'PASS':
        raise SystemExit('Ordering hold. Run --live or --refresh with network access.')
