# Pouring surfaces

These are the two triangle mesh sequences used by [case 01](../../cases/01_manipulation/README.md). Local frames 0–876 correspond to film frames 523–1399 at 30 Hz. [surface.py](../../cases/01_manipulation/soft/surface.py) reconstructed the surfaces from the particle simulation. The archives preserve every byte of the renderer caches, including the original coordinate quantization. They contain no particle velocities or solver state.

| Cache | Contents | Nonempty frames | Decoded bytes |
| --- | --- | ---: | ---: |
| `liquid.bin` | Bottle contents and lower surface in the receiving area | 877 | 200,817,026 |
| `drops.bin` | Stream and droplets above the pool cutoff | 125 | 5,019,212 |

## Use the replay

Run these commands from the repository root with Python and NumPy. The first command checks every index and verifies both decoded SHA-256 digests in memory. The second exports a single OBJ during the pour, at film frame 1003. The third restores both binary files for [the renderer](../../cases/01_manipulation/soft/render.cjs). Use fresh output names and allow 206 MB for the caches.

```sh
python3 exports/fluids/replay.py
python3 exports/fluids/replay.py --frame 480 --obj pour.obj
export LIQUID_DIR="$PWD/build/liquid"
python3 exports/fluids/replay.py --out "$LIQUID_DIR"
```

The OBJ uses metres, Y up. Each nonempty stream becomes one object. The exporter swaps the first two indices of every triangle as in [liquid.js](../../cases/01_manipulation/soft/liquid.js), then applies the one-based OBJ vertex offset. Import with recalculated normals. The browser renderer adds its own shading and normal smoothing.

## Encoding

Each little-endian record starts with two unsigned 32-bit counts for vertices and indices. The decoded payload contains interleaved signed 16-bit XYZ coordinates in units of 0.01 mm, then zero-based unsigned 16-bit triangle indices. The XZ files retain the headers and store the coordinates in three planes. Each plane and the flat index array start with an absolute value followed by successive differences modulo 65,536. Predictors reset per frame. Compression uses Python's XZ preset 3.
