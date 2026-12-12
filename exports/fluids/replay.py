"""Verify the pouring surfaces and optionally restore the renderer caches or one OBJ."""
import argparse
from contextlib import nullcontext
import hashlib
import lzma
from pathlib import Path
import struct
from tempfile import TemporaryDirectory

import numpy as np

HERE = Path(__file__).resolve().parent
FRAMES = 877
SHA256 = {
    'liquid': 'c935734882123eebb456f0d1b090b94ee256c25d17c46d3112b43f96878b9a27',
    'drops': 'ec0ab2f70acff53b4783c2566a262e0e85605545176fd1e960936f6336c043b9',
}


def decode(name, output=None, frame=None):
    """Restore the original little-endian vertex and index order before hashing."""
    sha = hashlib.sha256()
    selected = None
    total = active = 0
    with lzma.open(HERE / (name + '.delta.xz'), 'rb') as src:
        for k in range(FRAMES):
            header = src.read(8)
            if len(header) != 8:
                raise ValueError(f'Missing {name} frame {k}')
            n, m = struct.unpack('<II', header)
            if n > 65535 or m % 3 or m > 1_000_000:
                raise ValueError(f'Invalid counts in {name} frame {k}')
            payload = src.read(6*n + 2*m)
            if len(payload) != 6*n + 2*m:
                raise ValueError(f'Truncated {name} frame {k}')
            # Prefix sums wrap modulo 65536 and restart on each axis and frame.
            words = np.frombuffer(payload, dtype='<u2')
            xyz = np.cumsum(words[:3*n].reshape(3, n), axis=1, dtype=np.uint16)
            xyz = xyz.T.astype('<u2', copy=False).view('<i2')
            idx = np.cumsum(words[3*n:], dtype=np.uint16).astype('<u2', copy=False)
            if m and idx.max() >= n:
                raise ValueError(f'Invalid vertex index in {name} frame {k}')
            record = header + xyz.tobytes() + idx.tobytes()
            sha.update(record)
            if output is not None:
                output.write(record)
            if k == frame:
                selected = xyz, idx.reshape(-1, 3)
            total += m // 3
            active += int(m != 0)
        if src.read(1):
            raise ValueError(f'Unexpected bytes after {FRAMES} frames of {name}')
    if sha.hexdigest() != SHA256[name]:
        raise ValueError(f'SHA-256 mismatch for {name}.bin')
    print(f'{name}.bin verified, {FRAMES} frames, {active} nonempty, {total:,} triangles')
    return selected


def write_obj(path, frame, meshes):
    """Convert only the OBJ copy to the winding used by liquid.js."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x', encoding='ascii', newline='\n') as out:
        out.write(f'# Pouring surfaces in metres, Y up, case 01 frame {523+frame}\n')
        first = 1
        for name, (vertices, indices) in meshes.items():
            if not len(indices):
                continue
            out.write(f'o {name}\n')
            np.savetxt(out, vertices * 1e-5, fmt='v %.5f %.5f %.5f')
            faces = indices[:, [1, 0, 2]].astype(np.int64) + first
            np.savetxt(out, faces, fmt='f %d %d %d')
            first += len(vertices)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, help='Restore liquid.bin and drops.bin here')
    parser.add_argument('--frame', type=int, help='Local frame number from 0 to 876')
    parser.add_argument('--obj', type=Path, help='Write the selected frame to a new OBJ file')
    args = parser.parse_args()
    if (args.frame is None) != (args.obj is None):
        parser.error('Use --frame and --obj together')
    if args.frame is not None and not 0 <= args.frame < FRAMES:
        parser.error('Choose a frame between 0 and 876')
    if args.obj and args.obj.exists():
        parser.error('Choose a new OBJ path')
    if args.out:
        args.out.mkdir(parents=True, exist_ok=True)
        for name in SHA256:
            final = args.out / (name + '.bin')
            if final.exists() or (args.obj and args.obj.resolve() == final.resolve()):
                parser.error(f'Choose an output folder with no existing or conflicting {final.name}')
    meshes = {}
    # Publish the pair only after verifying both complete streams.
    with TemporaryDirectory(dir=args.out) if args.out else nullcontext() as tmp:
        for name in SHA256:
            dest = (Path(tmp) / (name + '.bin')).open('wb') if tmp else nullcontext()
            with dest as output:
                meshes[name] = decode(name, output, args.frame)
        if tmp:
            for name in SHA256:
                filename = name + '.bin'
                (Path(tmp) / filename).rename(args.out / filename)
    if args.obj:
        write_obj(args.obj, args.frame, meshes)


if __name__ == '__main__':
    main()
