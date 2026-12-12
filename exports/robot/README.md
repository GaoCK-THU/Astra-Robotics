# Panda arm in the cable routing scene

[panda.glb](panda.glb) is a self-contained glTF 2.0 model of the first arm at case 01 video frame 1728 (57.6 s). The pose is sample 100 in [04_routing.npz](../01_manipulation/04_routing.npz). Import it in metres with Y up. Expand `panda_link0` to find seven moving links, a hand and two fingers. The model is a static visual snapshot with no dynamics or joint constraints.

Run these commands here with Python and NumPy. The first regenerates the sample. The second exports the other arm at the end of the motion. Existing output files will be replaced.

```sh
python3 export.py
python3 export.py --arm 1 --pose 210 --out other-arm.glb
```

Choose pose indices 0–210 using [timeline.csv](../01_manipulation/timeline.csv). The exporter converts the recorded world transforms to local link transforms using the hierarchy in [prepare.py](../../cases/01_manipulation/assembly/prepare.py). It checks fixed joint offsets against [the pose template](../../vendor/pose.json). The 58 visual meshes preserve all 69,672 vertices and 134,888 triangles from [the packed model](../../vendor/panda.json). The exporter calculates vertex normals and uses standard PBR materials to approximate the [renderer](../../cases/01_manipulation/assembly/scene.js) finishes. Studio lights and custom shaders are omitted.

## Attribution

The Franka Emika Panda geometry comes from MuJoCo Menagerie under the [Apache License 2.0](../../vendor/PANDA-LICENSE.txt). This GLB converts the packed geometry, adds the posed hierarchy and assigns new materials. Retain the license and [third-party notices](../../THIRD_PARTY.md) when redistributing the model.
