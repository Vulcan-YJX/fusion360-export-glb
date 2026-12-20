import json
import math
from pathlib import Path
import struct
import tempfile
import unittest

from FusionExportGLB import sim_format as fmt


def translation(x, y, z):
    return fmt.IDENTITY[:12] + [x, y, z, 1]


def part(pid, cad_parent, pose=None):
    return {'id': pid, 'name': pid, 'cadParent': cad_parent,
            'visibleInFusion': True, 'worldFromPartAtReference': pose or fmt.IDENTITY}


def hinge(jid, moving, fixed, pivot):
    return {'id': jid, 'type': 'revolute', 'parts': [moving, fixed], 'referenceValue': .25,
            'axisWorldAtReference': [0,0,1], 'pivotWorldAtReferenceM': pivot}


class FormatTests(unittest.TestCase):
    def assert_vector(self, actual, expected):
        self.assertEqual(len(actual), len(expected))
        for a, b in zip(actual, expected):
            self.assertAlmostEqual(a, b)

    def test_reverse_joint_when_reference_side_is_the_child(self):
        parts = [part('base', None), part('slide', 'base', translation(2, 3, 4))]
        j = {'id': 'j0', 'type': 'prismatic', 'parts': ['base', 'slide'], 'referenceValue': .1,
             'axisWorldAtReference': [1, 0, 0], 'pivotWorldAtReferenceM': [0, 0, 0]}
        edge, = fmt.build_tree(parts, [j], [])['edges']
        self.assertEqual(edge['parent'], 'base')
        self.assert_vector(fmt.joint_pose(edge, j, .3)[12:15], [1.8,3,4])

    def test_revolute_preserves_pivot_and_reference_pose(self):
        parts = [part('base', None), part('arm', 'base', translation(2, 0, 0))]
        j = hinge('j0', 'arm', 'base', [1, 0, 0])
        edge, = fmt.build_tree(parts, [j], [])['edges']
        self.assert_vector(fmt.joint_pose(edge, j, .25), parts[1]['worldFromPartAtReference'])
        new = fmt.joint_pose(edge, j, .25 + math.pi/2)
        self.assert_vector(new[12:15], [1,1,0])
        self.assert_vector(fmt.multiply(fmt.inverse(new), new), fmt.IDENTITY)

    def test_four_bar_retains_non_tree_revolute_joint(self):
        parts = [part(k, 'base' if i else None) for i,k in enumerate(('base','a','b','c'))]
        joints = [hinge('j0','a','base',[0,0,0]), hinge('j1','b','a',[0,1,0]),
                  hinge('j2','c','b',[2,1,0]), hinge('j3','c','base',[2,0,0])]
        tree = fmt.build_tree(parts, joints, [])
        self.assertEqual(len(tree['edges']), 3)
        self.assertEqual(tree['closureConstraints'], [{'type': 'joint', 'joint': 'j3'}])
        self.assertEqual(joints[3]['pivotWorldAtReferenceM'], [2,0,0])

    def test_glb_header_basis_and_position_accessor(self):
        glb = fmt.GLB()
        p = part('p0', None, translation(.2,.3,.4))
        primitive = glb.primitive([0,0,0, .01,0,0, 0,.01,0], [0,0,1]*3, [0,1,2], (1,1,1,1))
        self.assertEqual(glb.node(p, [primitive]), 1)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'machine.glb'
            glb.write(path)
            payload = path.read_bytes()
        magic, version, length, json_size, chunk = struct.unpack_from('<4sIII4s', payload)
        self.assertEqual((magic, version, length, chunk), (b'glTF', 2, len(payload), b'JSON'))
        self.assertEqual(json_size % 4, 0)
        doc = json.loads(payload[20:20+json_size])
        bin_size, bin_type = struct.unpack_from('<I4s', payload, 20+json_size)
        self.assertEqual(bin_type, b'BIN\0')
        self.assertEqual(bin_size, doc['buffers'][0]['byteLength'])
        self.assertEqual(doc['nodes'][1]['extras']['partId'], 'p0')
        self.assert_vector(fmt.apply(doc['nodes'][0]['matrix'], doc['nodes'][1]['matrix'][12:15]), [.2,.4,-.3])
        acc = doc['accessors'][primitive['attributes']['POSITION']]
        view = doc['bufferViews'][acc['bufferView']]
        self.assert_vector(acc['max'], [.01,.01,0])
        self.assert_vector(struct.unpack_from('<9f', payload, 28+json_size+view['byteOffset']),
                           [0,0,0, .01,0,0, 0,.01,0])


if __name__ == '__main__':
    unittest.main()
