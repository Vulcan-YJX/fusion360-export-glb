"""Offline K300 V5 drawer acceptance test against Fusion's existing motion.json."""
import argparse
import json
import math
from pathlib import Path
import struct

from FusionExportGLB import sim_format as fmt


def close(actual, expected, where, tol=2e-7):
    if len(actual) != len(expected) or any(not math.isclose(a, b, rel_tol=0, abs_tol=tol)
                                            for a,b in zip(actual, expected)):
        raise ValueError(f'{where}: got {actual}, expected {expected}')


def verify(data, motion):
    profile = data['profile']
    if not profile or profile['id'] != 'ultron-k300-v5-drawer':
        raise ValueError('Not a K300 V5 drawer export.')
    if (len(data['joints']) != motion['joint_count'] or
            {l['name'] for l in data['motionLinks']} != set(motion['links']) or
            data['kinematicTree']['closureConstraints']):
        raise ValueError('K300 V5 joint/link/closure signature does not match the Fusion record.')
    joints = {j['id']: j for j in data['joints']}
    feed = profile['feedAxes']
    drives = profile['driveJoints']
    passive = profile['passiveJoints']
    links = data['motionLinks']
    tree = data['kinematicTree']
    parts = {p['id']:p for p in data['parts']}
    park = [-205, -210, 590, 0, 0]  # The frame used by K300's Fusion motion.json.

    def solve(q):
        # Propagate inputs in their recorded direction. Order is intentionally arbitrary.
        pending = list(links)
        while pending:
            new = []
            for link in pending:
                a, b = (link[k]['joint'] for k in ('one','two'))
                if a not in q:
                    new.append(link)
                    continue
                qa0, qb0 = (joints[k]['referenceValue'] for k in (a,b))
                value = qb0 + link['twoPerOne']*(q[a]-qa0)
                if b in q:
                    close([value], [q[b]], f'contradictory coupling {link["name"]}')
                q[b] = value
            if len(new) == len(pending):
                raise ValueError('Unresolved coupling chain.')
            pending = new
        world = {tree['root']: parts[tree['root']]['worldFromPartAtReference']}
        for edge in tree['edges']:
            j = joints.get(edge.get('joint'))
            value = q[j['id']] if j and j['type'] != 'fixed' else None
            world[edge['child']] = fmt.multiply(world[edge['parent']], fmt.joint_pose(edge, j, value))
        return world

    def frame(name, world):
        f = profile['frames'][name]
        return fmt.multiply(world[f['part']], f['partFromFrame'])

    for n, row in enumerate(motion['waypoints'], 1):
        q = {drives[k]: math.radians(v) for k,v in zip('XYZAC', row['MX_MY_MZ_MA_MC_deg'])}
        q[profile['auxiliaryAxes']['drawer']] = 0
        world = solve(q)
        expected_q = [(v-h)/1000 if k in 'XYZ' else math.radians(v-h)
                      for k,v,h in zip('XYZAC', row['pose'], park)]
        close([q[feed[k]] for k in 'XYZAC'], expected_q, f'waypoint {n} feed axes')
        close([q[passive[k]] for k in ('YS','ZN')], [math.radians(row[k+'_deg']) for k in ('YS','ZN')],
              f'waypoint {n} Y/Z timing drives')
        tcp, stock = frame('tcp', world), frame('stockBaseCenter', world)
        expected_tip = [x/1000 for x in row['tip_mm']]
        expected_r = row['stock_R']
        a = math.radians(row['pose'][3])
        expected_stock = [0, .15*math.sin(a), .390-.15*math.cos(a)]
        close(tcp[12:15], expected_tip, f'waypoint {n} TCP (machine)')
        close(stock[12:15], expected_stock, f'waypoint {n} stock center')
        close([stock[4*c+r] for r in range(3) for c in range(3)], expected_r, f'waypoint {n} stock rotation')
        stock_from_tcp = fmt.multiply(fmt.inverse(stock), tcp)
        expected_pos = [sum(expected_r[3*r+i]*(expected_tip[r]-expected_stock[r]) for r in range(3))
                        for i in range(3)]
        close(stock_from_tcp[12:15], expected_pos, f'waypoint {n} TCP (stock)')
        close([stock_from_tcp[4*c+r] for c in range(3) for r in range(3)], expected_r,
              f'waypoint {n} TCP rotation (stock)')

    drawer = profile['auxiliaryAxes']['drawer']
    edge = next(e for e in tree['edges'] if e.get('joint') == drawer)
    parked = fmt.joint_pose(edge, joints[drawer], 0)
    for mm in motion['bin_y_mm']:
        moved = fmt.joint_pose(edge, joints[drawer], mm/1000)
        close(fmt.multiply(moved, fmt.inverse(parked))[12:15], [0, mm/1000, 0], 'drawer')


def check_glb(bundle, data):
    with (bundle / data['geometry']['file']).open('rb') as f:
        magic, version, size, length, chunk = struct.unpack('<4sIII4s', f.read(20))
        if (magic,version,chunk) != (b'glTF',2,b'JSON') or size != (bundle / data['geometry']['file']).stat().st_size:
            raise ValueError('Invalid GLB container.')
        glb = json.loads(f.read(length))
    close(glb['nodes'][0]['matrix'], data['geometry']['glbFromMachineWorld'], 'GLB basis')
    for part in data['parts']:
        n = glb['nodes'][part['glbNode']]
        if n['extras']['partId'] != part['id'] or ('mesh' in n) != part['hasMesh']:
            raise ValueError('GLB node does not match machine.json.')
        close(n['matrix'], part['worldFromPartAtReference'], f'GLB node {part["id"]}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bundle', type=Path, help='Directory containing machine.json and machine.glb')
    parser.add_argument('motion', type=Path, help='K300 V5_drawer/motion.json from Fusion')
    args = parser.parse_args()
    motion = json.loads(args.motion.read_text(encoding='utf-8'))
    data = json.loads((args.bundle/'machine.json').read_text(encoding='utf-8'))
    check_glb(args.bundle, data)
    verify(data, motion)
    print(f'K300 OK: {len(motion["waypoints"])} waypoints, {len(motion["bin_y_mm"])} drawer positions; '
          'TCP, stock orientation, transmission and GLB node mapping verified.')


if __name__ == '__main__':
    main()
