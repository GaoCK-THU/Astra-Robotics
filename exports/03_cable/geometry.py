"""Export selected simulated cable frames as independent, Y-up glTF 2.0 files."""
import argparse
import json
from pathlib import Path
import struct

import numpy as np

HERE = Path(__file__).resolve().parent
RADIUS = 0.0045  # metres, dynamics/cable.cpp
MARKER = 0.007  # display glyph radius in metres


def unit_mesh(sphere, sides=24):
    """Unit sphere or closed unit-radius cylinder from y=0 to y=1."""
    v, normals, faces = [], [], []
    rings = 12 if sphere else 1
    angles = np.arange(sides) * 2 * np.pi / sides
    radial = np.column_stack((np.cos(angles), np.zeros(sides), np.sin(angles)))
    for k in range(rings + 1):
        a = np.pi * k / rings
        ring = radial * np.sin(a) + [0, np.cos(a), 0] if sphere else radial + [0, 1-k, 0]
        v.extend(ring)
        normals.extend(ring if sphere else radial)
    for k in range(rings):
        for j in range(sides):
            p, q = k*sides+j, k*sides+(j+1) % sides
            if k or not sphere:
                faces.append([p, q, p+sides])
            if k < rings-1 or not sphere:
                faces.append([p+sides, q, q+sides])
    if not sphere:
        for y, sign in ((1, 1), (0, -1)):
            start = len(v)
            v.extend(radial + [0, y, 0])
            normals.extend([[0, sign, 0]] * sides)
            for j in range(1, sides-1):
                face = [start, start+j+1, start+j]
                faces.append(face if sign == 1 else face[::-1])
    return np.array(v, '<f4'), np.array(normals, '<f4'), np.array(faces, '<u2').ravel()


def model(frame, points):
    binary, views, accessors = bytearray(), [], []

    def add(data):
        index = data.ndim == 1
        views.append(dict(buffer=0, byteOffset=len(binary), byteLength=data.nbytes,
                          target=34963 if index else 34962))
        binary.extend(data.tobytes())
        binary.extend(b'\0' * (-len(binary) % 4))
        accessors.append(dict(bufferView=len(views)-1, componentType=5123 if index else 5126,
                              count=len(data), type='SCALAR' if index else 'VEC3',
                              min=np.atleast_1d(data.min(axis=0)).tolist(),
                              max=np.atleast_1d(data.max(axis=0)).tolist()))
        return len(accessors)-1

    meshes, materials, nodes = [], [], []
    palette = [('Cable', [.03, .07, .15]), ('TCP', [1, .25, .02]),
               ('Interior', [.82, .91, .96]), ('Clamp', [.01, .56, .43])]
    for i, (label, color) in enumerate(palette):
        if i < 2:
            pos, normal, indices = map(add, unit_mesh(i == 1))
        materials.append(dict(name=label, pbrMetallicRoughness=dict(
            baseColorFactor=color+[1], metallicFactor=0, roughnessFactor=.49)))
        meshes.append(dict(name=label, primitives=[dict(
            attributes=dict(POSITION=pos, NORMAL=normal), indices=indices, material=i)]))
    for i, point in enumerate(points):
        nodes.append(dict(name=f'Marker {i+1:02}', mesh=1 if i == 0 else 3 if i == 9 else 2,
                          translation=point.tolist(), scale=[MARKER]*3))
    for i, delta in enumerate(np.diff(points, axis=0)):
        length = np.linalg.norm(delta)
        x, y, z = delta / length
        quat = np.array([z, 0, -x, 1+y])  # shortest rotation from +Y
        if np.linalg.norm(quat) < 1e-12:
            quat = np.array([1., 0, 0, 0])
        quat /= np.linalg.norm(quat)
        nodes.append(dict(name=f'Link {i+1:02}', mesh=0, translation=points[i].tolist(),
                          rotation=quat.tolist(), scale=[RADIUS, float(length), RADIUS]))
    doc = dict(asset=dict(version='2.0'), scene=0, scenes=[dict(name=f'Cable {frame}',
               nodes=list(range(len(nodes))), extras=dict(frame=frame, radius_m=RADIUS,
               linear_density_kg_m=.043))], nodes=nodes, meshes=meshes, materials=materials,
               accessors=accessors, bufferViews=views, buffers=[dict(byteLength=len(binary))])
    header = json.dumps(doc, allow_nan=False, separators=(',', ':')).encode()
    header += b' ' * (-len(header) % 4)
    return (struct.pack('<4sIII4s', b'glTF', 2, 28+len(header)+len(binary), len(header), b'JSON')
            + header + struct.pack('<I4s', len(binary), b'BIN\0') + binary)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('frames', nargs='*', type=int, default=[725], help='Global frame numbers')
    parser.add_argument('--out', type=Path, default=Path.cwd())
    args = parser.parse_args()
    rows = np.loadtxt(HERE / 'markers.csv', delimiter=',', skiprows=1).reshape(-1, 10, 10)
    if any(i < 0 or i >= len(rows) for i in args.frames):
        parser.error(f'Frames must be between 0 and {len(rows)-1}')
    args.out.mkdir(parents=True, exist_ok=True)
    for i in args.frames:
        np.testing.assert_equal(rows[i, :, 3], np.arange(1, 11))
        np.testing.assert_equal(rows[i, :, 0], np.full(10, i))
        dest = args.out / f'cable_{i:04d}.glb'
        dest.write_bytes(model(i, rows[i, :, 4:7] / 1000))
        print(dest.name)
