# 01 · Deformable object manipulation

Nine simulations share a 1,280 × 720 timeline. The export contains 2,806 frames at 30 fps (93.53 seconds), with no audio. All ranges below count from zero and include both endpoints.

| Frames | Scene | Main implementation |
| --- | --- | --- |
| 0–522 | Load and close a travel bag | `soft/zippers.py`, `soft/loads/bags.cpp`, `soft/cutaway.js` |
| 523–1399 | Open, squeeze, pour and recap a bottle | `soft/bottle.js`, `soft/data.py`, `soft/pour/full.py`, `soft/pour/full.cpp`, `soft/surface.py` |
| 1400–1615 | Move a gantry cable | `soft/mechanics.py` |
| 1616–1861 | Route a cable around three guides | `assembly/drivers.py`, `assembly/kernel.cpp` |
| 1862–2068 | Drape cloth over a mold | `assembly/drivers.py`, `assembly/kernel.cpp` |
| 2069–2225 | Seat an O-ring | `assembly/seal.py`, `assembly/kernel.cpp` |
| 2226–2372 | Fit a hose over a barbed connector | `assembly/drivers.py`, `assembly/kernel.cpp` |
| 2373–2527 | Insert a flat cable and close the latch | `soft/connector.py` |
| 2528–2805 | Load and close a zip-seal bag | `soft/zippers.py`, `soft/loads/bags.cpp` |

## Start with the CPU check

Run from this directory in a writable copy of the complete source tree. The shared robot geometry, pose templates, renderer and notices live in `../../vendor`. No reference footage, remote account or external simulation service is used.

```sh
python3 -m pip install numpy scipy
bash run.sh smoke
```

This step builds a temporary C++17 solver, runs all six workcell variants, checks both closures, the gantry cable, the connector and the bottle commands, and checks mass conservation in the saved fluid readings. It needs Python 3.12, NumPy, SciPy and a C++17 compiler. Set `PYTHON` and `CXX` to override the interpreter and compiler. The default command is `smoke`.

## Check the bag geometry

After installing the JavaScript dependencies, run `python3 soft/check_clearance.py` here. It builds a temporary Node bundle and checks the travel bag over 523 rendered poses, including the 150 frames of the transfer. The test inspects the meshes, including the two separated liners and the zipper guides. It reports the smallest sampled distances between the bottle, handles, fingers, paddles and teeth. These are discrete-frame checks on this motion. Intermediate motion and other contact pairs require separate checks.

To check the vial physics without re-running the liquid stage, use `bash run.sh grasp` with the PhysX CPU libraries configured. The command runs both the closed and open gripper tests and regenerates the payload tracks using the supplied rail states. Set `PX_INCLUDE` and `PX_LIB` to the SDK headers and static libraries. On macOS this requires a separately built CPU-only PhysX SDK with PVD disabled. The GPU liquid stage still requires Linux and CUDA.

## Recompute and render

The full pipeline also needs PyMCubes, OpenCV, bash, GNU coreutils, Node.js, esbuild, Playwright, FFmpeg and DejaVu Sans regular and bold. Install the JavaScript dependencies at the source root. Use a Chrome installation with WebGL 2, WebCodecs and H.264 encoding. Set `CHROME` to the executable and `FONT_DIR` to the directory containing `DejaVuSans.ttf` and `DejaVuSans-Bold.ttf`. The renderers also honor `ESBUILD` and `FFMPEG`.

The fluid solver requires a Linux GPU host, CUDA and the PhysX 5.6.1 SDK. Use a matching release build with GPU support. Set `PHYSX_ROOT_DIR` to the SDK directory containing `include/PxPhysicsAPI.h`, `PX_LIB` to the directory with `libPhysX*_static.a` (or `libPhysX*_static_64.a`) and `libPhysXGpu.so`, and `CUDA_HOME` to the CUDA installation. You may also point `PX_INCLUDE` directly at the header directory. These external dependencies are not redistributed here. Reserve at least 2 GB of scratch space beyond the dependencies. The particle file alone uses about 505 MB.

```sh
python3 -m pip install PyMCubes opencv-python-headless
bash run.sh all
```

The script compiles the PhysX programs, computes each scene, validates the time series, renders three segments and joins the video streams without a second compression pass. It decodes the result and checks frame counts, frame rate and size. The output is `build/01_manipulation.mp4`. Rerunning replaces generated data and videos in the working copy.

Individual stages can run on different hosts.

| Command | Result |
| --- | --- |
| `bash run.sh soft` | Solve the five scenes in `soft`, including both payloads and the GPU liquid. Write mesh streams, state snapshots and telemetry. |
| `bash run.sh workcell` | Solve the four scenes in `assembly`, generate arm poses by inverse kinematics, validate the timing and write `assembly/active.json` and `assembly/signals.csv`. |
| `bash run.sh physics` | Run both stages above. |
| `bash run.sh render` | Render a completed physics run. |

To render elsewhere, transfer the working copy with `assembly/active.json`, `soft/liquid.bin`, `soft/drops.bin` and all the generated JSON files, including `soft/loads/tracks.json`. Do not mix results from different runs. For the included run, the assembly cache and snapshots are already present. From the repository root, run `python3 exports/fluids/replay.py --out build/liquid`, then `LIQUID_DIR="$PWD/build/liquid" bash cases/01_manipulation/run.sh render`. The [fluid guide](../../exports/fluids/README.md) describes the surface data. A new physics run generates the raw particle dump locally.

## Check the printed bottle wall

Run `node soft/check_bottle.js` after generating the liquid cache. Set `LIQUID_DIR` to use the same cache on a different render host. This check also runs before the rendering stage. It compares the liquid surface vertices against the wall between local heights −45 mm and +24 mm in all 877 bottle poses and checks the seam and print geometry. The clearance test samples the reconstructed surface at video frames. It does not test continuous contact between simulation substeps.

The generic COLA print occupies side faces of the PET mesh, with shared boundaries at −6 and +18 mm. All shots use the same mesh, material coordinates and radial displacements. The wall interpolates the 96-node solution along the bottle axis with less deformation at the stiff shoulders and base. The visible pad surfaces follow that section. The independent rigid container in the fluid solver has prescribed motion. Changing the print or the optical parameters does not update any measured volume.

## Inputs, measurements and scope

- The controllers replay calibrated commands. `soft/controls.npz`, `soft/motors.json`, `soft/switch.json` and `soft/pour/u1.json` hold the driving inputs. The camera settings are in `soft/camera.js`, `soft/optics.json` and `assembly/scene.js`. The bag and connector views use procedural geometry. The articulated arms use the shared mesh and pose data.
- The small state snapshots shipped in `soft` are the export inputs for the released video. The physics stage regenerates `state.json`, `lock.json`, `zippers.json`, `connector.json`, `volume.json` and `loads/tracks.json`. These files serve as numerical regression fixtures for the CPU check. They do not set physics targets.
- The vial starts on a 6.5 mm dock. A prescribed gripper descends, closes, lifts and releases. A compliant pad model applies the normal loads and limits shear by the friction available on both sides of the cap. PhysX 5.6.1 integrates the free rigid body at 1,440 Hz on the CPU. The renderer reads the jaw commands, pad compression and body poses from that run. The soft stage repeats the very same motion with open pads and checks that the vial stays on the dock. See `soft/loads/check_grasp.py`. In `loads/tracks.json`, each `vialGrip` entry contains the unloaded half-gap (m), both normal forces (N), tangential force magnitude (N) and tangential offset (m).
- A spring model solves closure at 51 and 23 sites. Payload motion after release uses rigid-body contacts at 1,440 Hz. The bag surface is a visual model, with no full two-way coupling to the grippers. Bottle wall deformation uses a separate 96-point section. The liquid sees a moving rigid container.
- The fluid simulation advances 48,000 particles at 600 Hz. `soft/surface.py` reads all 877 particle frames, verifies the run-specific SHA-256 and exports mesh geometry and `soft/pour/telemetry.csv`. The four volume categories sum to 345 mL. GPU arithmetic and codec implementations can produce small differences between runs.
- Workcell integration rates are 2,400, 960, 4,800 and 5,760 Hz, respectively. `assembly/signals.csv` records 120 Hz samples. Each run label identifies a scene and variant. The video uses every fourth sample for routing and every third sample for the other workcell scenes, with holds at the cuts. The plots use these samples directly. The workcell uses prescribed gripper motion, planar wire contact, cloth without self-contact and an axisymmetric hose model. Workpiece loads do not feed back into the robot joints.
- The inputs were estimated from visible motion and camera geometry. Quantities shown on screen are simulation results. They have not been validated against physical instrumentation.
