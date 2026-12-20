"""Format helpers shared by the Fusion script and offline tests. No adsk dependency."""
from collections import defaultdict, deque
import json
import math
import struct
from array import array
from sys import byteorder

IDENTITY = [1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1.]
# Column-major. Rotate -90 degrees about X: (x, y, z) -> (x, z, -y).
GLTF_FROM_FUSION = [1, 0, 0, 0, 0, 0, -1, 0, 0, 1, 0, 0, 0, 0, 0, 1]


def multiply(a, b):
    return [sum(a[4*k+r]*b[4*c+k] for k in range(4)) for c in range(4) for r in range(4)]


def apply(m, xyz, point=True):
    return [sum(m[4*c+r]*xyz[c] for c in range(3)) + (m[12+r] if point else 0)
            for r in range(3)]


def inverse(m):
    # The exporter only accepts proper rigid transforms.
    inv = [m[4*r+c] for c in range(4) for r in range(4)]
    inv[3] = inv[7] = inv[11] = 0.
    inv[12:15] = apply(inv, [-v for v in m[12:15]], False)
    return inv


def motion_delta(kind, axis, pivot, delta):
    m = IDENTITY.copy()
    if kind == 'prismatic':
        m[12:15] = [v * delta for v in axis]
    elif kind == 'revolute':
        x, y, z = axis
        c, s = math.cos(delta), math.sin(delta)
        t = 1 - c
        m[:12] = [c+x*x*t, y*x*t+z*s, z*x*t-y*s, 0,
                  x*y*t-z*s, c+y*y*t, z*y*t+x*s, 0,
                  x*z*t+y*s, y*z*t-x*s, c+z*z*t, 0]
        m[12:15] = [a-b for a, b in zip(pivot, apply(m, pivot, False))]
    elif kind != 'fixed':
        raise ValueError(f'Unknown joint type: {kind}')
    return m


def joint_pose(edge, joint, q):
    if not joint or joint['type'] == 'fixed':
        return edge['parentFromChildAtReference']
    return multiply(motion_delta(joint['type'], edge['axisInParent'], edge['pivotInParentM'],
                                 q - joint['referenceValue']), edge['parentFromChildAtReference'])


def build_tree(parts, joints, fixed_edges):
    """Take a spanning tree without deleting the original joints or non-tree constraints."""
    world = {p['id']: p['worldFromPartAtReference'] for p in parts}
    root = parts[0]['id']
    sets = {k: k for k in world}
    adj = defaultdict(list)
    loops = []

    def find(k):
        while sets[k] != k:
            sets[k] = sets[sets[k]]
            k = sets[k]
        return k

    def connect(a, b, edge, retain_cycle=True):
        if find(a) == find(b):
            if retain_cycle:
                loops.append(edge)
            return False
        sets[find(a)] = find(b)
        adj[a].append((b, edge))
        adj[b].append((a, edge))
        return True

    def add_fixed(a, b, source):
        connect(a, b, {'type': 'fixed', 'parts': [a, b], 'source': source,
                       'oneFromTwoAtReference': multiply(inverse(world[a]), world[b])}, False)

    for a, b, source in fixed_edges:
        add_fixed(a, b, source)
    for j in sorted(joints, key=lambda item: item['type'] != 'fixed'):
        connect(*j['parts'], {'type': 'joint', 'joint': j['id']})
    for p in parts[1:]:  # parent occurrence comes first
        if p.get('cadParent') and find(p['id']) != find(p['cadParent']):
            add_fixed(p['cadParent'], p['id'], 'assumedCadParent')

    by_id = {j['id']: j for j in joints}
    edges, seen, queue = [], {root}, deque([root])
    while queue:
        parent = queue.popleft()
        for child, link in adj[parent]:
            if child in seen:
                continue
            seen.add(child)
            queue.append(child)
            inv = inverse(world[parent])
            edge = {'parent': parent, 'child': child,
                    'parentFromChildAtReference': multiply(inv, world[child])}
            if link['type'] == 'joint':
                j = by_id[link['joint']]
                edge['joint'] = j['id']
                if j['type'] != 'fixed':
                    # Fusion positive motion is occurrenceOne relative to occurrenceTwo.
                    sign = 1 if child == j['parts'][0] else -1
                    edge['axisInParent'] = [sign*v for v in apply(inv, j['axisWorldAtReference'], False)]
                    edge['pivotInParentM'] = apply(inv, j['pivotWorldAtReferenceM'])
            else:
                edge['source'] = link['source']
            edges.append(edge)
    if seen != world.keys():
        raise ValueError('Kinematic tree does not reach all occurrences.')
    return {'root': root, 'edges': edges, 'closureConstraints': loops}


class GLB:
    def __init__(self):
        self.data = {'asset': {'version': '2.0', 'generator': 'fusion360-export-glb'},
                     'scene': 0, 'scenes': [{'nodes': [0]}],
                     'nodes': [{'name': 'Fusion Z-up to glTF Y-up', 'matrix': GLTF_FROM_FUSION,
                                'children': []}],
                     'meshes': [], 'accessors': [], 'bufferViews': [], 'materials': []}
        self.binary = bytearray()
        self.materials = {}

    def accessor(self, values, code, component_type, width, target, bounds=False):
        payload = array(code, values)
        if byteorder != 'little':
            payload.byteswap()
        views, accessors = self.data['bufferViews'], self.data['accessors']
        desc = {'bufferView': len(views), 'componentType': component_type,
                'type': {1: 'SCALAR', 3: 'VEC3'}[width], 'count': len(values)//width}
        if bounds:
            floats = array(code, values)
            desc.update(min=[min(floats[i::width]) for i in range(width)],
                        max=[max(floats[i::width]) for i in range(width)])
        views.append({'buffer': 0, 'byteOffset': len(self.binary), 'byteLength': len(payload)*payload.itemsize,
                      'target': target})
        self.binary.extend(payload.tobytes())
        accessors.append(desc)
        return len(accessors)-1

    def primitive(self, xyz, normals, indices, rgba):
        if (not xyz or len(xyz) % 3 or not indices or len(indices) % 3 or
                min(indices) < 0 or max(indices) >= len(xyz)//3):
            raise ValueError('Invalid triangle mesh.')
        attrs = {'POSITION': self.accessor(xyz, 'f', 5126, 3, 34962, bounds=True)}
        if len(normals) == len(xyz):
            attrs['NORMAL'] = self.accessor(normals, 'f', 5126, 3, 34962)
        if rgba not in self.materials:
            material = {'pbrMetallicRoughness': {'baseColorFactor': rgba, 'metallicFactor': 0, 'roughnessFactor': .8}}
            if rgba[-1] < 1:
                material['alphaMode'] = 'BLEND'
            self.materials[rgba] = len(self.data['materials'])
            self.data['materials'].append(material)
        return {'attributes': attrs, 'indices': self.accessor(indices, 'I', 5125, 1, 34963),
                'material': self.materials[rgba]}

    def node(self, part, primitives):
        idx = len(self.data['nodes'])
        node = {'name': part['name'], 'matrix': part['worldFromPartAtReference'],
                'extras': {'partId': part['id'], 'visibleInFusion': part['visibleInFusion']}}
        if primitives:
            node['mesh'] = len(self.data['meshes'])
            self.data['meshes'].append({'name': part['name'], 'primitives': primitives})
        self.data['nodes'][0]['children'].append(idx)
        self.data['nodes'].append(node)
        return idx

    def write(self, path):
        data = self.data.copy()
        if self.binary:
            data['buffers'] = [{'byteLength': len(self.binary)}]
        else:
            for key in ('bufferViews', 'accessors', 'meshes', 'materials'):
                del data[key]
        text = json.dumps(data, ensure_ascii=False, separators=(',', ':'), allow_nan=False).encode('utf-8')
        text += b' ' * (-len(text) % 4)
        size = 20 + len(text) + (8 + len(self.binary) if self.binary else 0)
        with path.open('wb') as f:
            f.write(struct.pack('<4sIII4s', b'glTF', 2, size, len(text), b'JSON'))
            f.write(text)
            if self.binary:
                f.write(struct.pack('<I4s', len(self.binary), b'BIN\0'))
                f.write(self.binary)
