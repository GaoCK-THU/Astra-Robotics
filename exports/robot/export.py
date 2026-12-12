"""Assemble a static Panda link hierarchy from a case 01 routing pose."""
import argparse
import base64
import json
from pathlib import Path
import struct

import numpy as np

HERE = Path(__file__).resolve().parent
VENDOR = HERE.parents[1] / 'vendor'
PARENTS = [-1, 0, 1, 2, 3, 4, 5, 6, 7, 8, 8]
NAMES = [f'panda_link{i}' for i in range(8)] + ['panda_hand', 'panda_finger_1', 'panda_finger_2']


def unit(q):
    return np.asarray(q) / np.linalg.norm(q)


def rotation(q):
    x, y, z, w = unit(q)
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + 2 * (w * cross + cross @ cross)


def relative(a, b):
    """Inverse parent rotation times child rotation, in XYZW order."""
    u, v = a[:3], b[:3]
    return unit(np.r_[a[3]*v - b[3]*u - np.cross(u, v), np.dot(a, b)])


def links(pose):
    # The same reference bodies and parent order as assembly/prepare.py.
    template = json.loads((VENDOR / 'pose.json').read_text())['50'][0]['frames'][0]['b']
    nodes = []
    for i, (xyzq, parent) in enumerate(zip(pose, PARENTS)):
        t, q = xyzq[:3], unit(xyzq[3:])
        if parent >= 0:
            nodes[parent]['children'].append(i)
            joint = pose[parent]
            t = rotation(joint[3:]).T @ (t - joint[:3])
            q = relative(joint[3:], q)
            if i <= 8:
                ref = np.array(template[parent])
                anchor = rotation(ref[3:]).T @ (template[i][:3] - ref[:3])
                np.testing.assert_allclose(t, anchor, atol=2e-6, rtol=0)
        nodes.append(dict(name=NAMES[i], children=[], translation=t.tolist(), rotation=q.tolist()))
    return nodes


def material(rgb, metalness, roughness):
    c = np.array([rgb >> 16, (rgb >> 8) & 255, rgb & 255]) / 255
    linear = np.where(c <= .04045, c/12.92, ((c+.055)/1.055)**2.4)
    return dict(pbrMetallicRoughness=dict(baseColorFactor=linear.tolist()+[1],
                metallicFactor=metalness, roughnessFactor=roughness))


def build(index, arm):
    with np.load(HERE.parent / '01_manipulation' / '04_routing.npz', allow_pickle=False) as run:
        pose = run['link_xyz_xyzw'][index, arm]
    nodes = links(pose)
    raw, views, accessors, meshes = bytearray(), [], [], []

    def add(a):
        faces = a.ndim == 1
        views.append(dict(buffer=0, byteOffset=len(raw), byteLength=a.nbytes,
                          target=34963 if faces else 34962))
        raw.extend(a.tobytes())
        raw.extend(b'\0' * (-len(raw) % 4))
        accessors.append(dict(bufferView=len(views)-1, componentType=5123 if faces else 5126,
                              count=len(a), type='SCALAR' if faces else 'VEC3',
                              min=np.atleast_1d(a.min(0)).tolist(), max=np.atleast_1d(a.max(0)).tolist()))
        return len(accessors)-1

    for i, part in enumerate(json.loads((VENDOR / 'panda.json').read_text())):
        xyz = np.frombuffer(base64.b64decode(part['pos']), '<f4').reshape(-1, 3)
        idx = np.frombuffer(base64.b64decode(part['idx']), '<u2').reshape(-1, 3)
        a, b, c = xyz[idx].astype(float).transpose(1, 0, 2)
        normals = np.zeros_like(xyz, dtype=float)
        np.add.at(normals, idx, np.cross(b-a, c-a)[:, None, :])
        normals /= np.linalg.norm(normals, axis=1, keepdims=True)
        attr = dict(POSITION=add(xyz), NORMAL=add(normals.astype('<f4')))
        parent = part['b'] - 1
        name = f'{NAMES[parent]}_visual_{i:02d}'
        meshes.append(dict(name=name, primitives=[dict(attributes=attr,
                           indices=add(idx.ravel()), material=part['m'])]))
        nodes[parent]['children'].append(len(nodes))
        nodes.append(dict(name=name, mesh=i, translation=part['xyz'], rotation=unit(part['rot']).tolist()))

    # Standard PBR equivalents of the workcell's robot() material overrides.
    white = material(0xe4e4e4, .022, .57)
    materials = [white, white, material(0x53555b, .22, .5), material(0xf43434, .12, .52),
                 material(0x318abf, .17, .32)]
    asset = dict(version='2.0', extras=dict(source='MuJoCo Menagerie, Franka Emika Panda',
                 license='Apache-2.0', changes='Converted to glTF with a posed link hierarchy and PBR materials'))
    scene = dict(name='Panda', nodes=[0], extras=dict(run='04_routing', pose=index, arm=arm))
    doc = dict(asset=asset, scene=0, scenes=[scene], nodes=nodes, meshes=meshes,
               accessors=accessors, materials=materials, bufferViews=views, buffers=[dict(byteLength=len(raw))])
    meta = json.dumps(doc, separators=(',', ':'), allow_nan=False).encode()
    meta += b' ' * (-len(meta) % 4)
    return (struct.pack('<4sIII4s', b'glTF', 2, 28+len(meta)+len(raw), len(meta), b'JSON')
            + meta + struct.pack('<I4s', len(raw), b'BIN\0') + raw)


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--pose', type=int, default=100, help='Routing pose index, 0 to 210')
    cli.add_argument('--arm', type=int, choices=(0, 1), default=0)
    cli.add_argument('--out', type=Path, default=Path('panda.glb'))
    args = cli.parse_args()
    if not 0 <= args.pose <= 210:
        cli.error('The routing pose index must be between 0 and 210')
    args.out.write_bytes(build(args.pose, args.arm))
    print(f'Wrote {args.out.name} for arm {args.arm}, pose {args.pose}')
