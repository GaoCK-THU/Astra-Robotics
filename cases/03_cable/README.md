# Cable motion calibration

The film runs for 66 seconds at 1280 × 720 and 25 fps. Both upper views are procedural renders. The left shows simulated cable motion and the right reconstructs reference observations in a laboratory scene. The lower plots show the simulated marker paths and the discrepancy from the reference over each of seven takes. The film is silent.

## Rebuild the released film

Start in this directory with Python 3.12, a C++17 compiler, Arial or DejaVu Sans and FFmpeg with libx264. The numerical replay is included so rendering needs no SDK, GPU, original footage or network connection once dependencies are installed.

```sh
python3 -m pip install -r requirements.txt
sh run.sh smoke
sh run.sh render
```

The smoke test reconstructs all terminal commands, verifies each take by SHA-256, recomputes the chart values and renders frames 0, 725 and 1649. The full render builds the rasterizer, solves the continuous arm trajectory, writes `03.mp4`, `trace.csv`, `statistics.json` and `continuous_control.npz`, then verifies the video and arm geometry. Set `PYTHON` and `FFMPEG` to override the executables. Use a fresh copy for experiments because rebuilds replace local outputs.

## Recompute the dynamics

The reference run used the Linux x86-64 PhysX 5.6.1 CPU SDK. Supply the matching headers and static release libraries separately. Set `PHYSX_ROOT_DIR` to the SDK directory containing `include/PxPhysicsAPI.h` and `PX_LIB` to the directory with the static libraries. You can instead point `PX_INCLUDE` directly at the headers. The Linux build handles both `libPhysX_static.a` and `libPhysX_static_64.a` naming conventions.

```sh
sh run.sh simulate
sh run.sh render
```

The first command builds the solvers and replaces `dynamics/raw.txt` and `dynamics/runs.json` with a new run. Compare to the shipped numerical replay in a separate clean copy. Compiler, math libraries, architecture, SDK versions, fonts and encoding can change the bytes. The check compares each run with its own manifest and checks the controller text exactly. A platform difference in the last serialized digit can cause a failed input hash.

## What is simulated

1. `dynamics/observed.txt` stores nine nominal rest lengths followed by a reset flag, two endpoint positions in metres and two direction vectors per frame. These measurements were estimated from video. The source contains no raw motion capture. Segment-length assumptions and camera geometry affect those estimates.
2. `controls.py` in the dynamics directory applies the 106 constant parameters for each take. Terminal spring targets are limited to 10 mm of travel. This compliance is a modeling assumption. The simulator reads the boundary commands and material settings. Internal markers receive no tracking force.
3. `dynamics/cable.cpp` integrates nine circular rigid links, ten D6 joints and two kinematic terminals. The linear mass density is 43 g/m and the radius is 4.5 mm. The simulation uses gravity, stretch, shear, drag and bending resistance, with free axial spin. It omits self-contact and table contact. The TGS solver warms up for 0.8 s and then runs 20 steps of 2 ms per displayed frame. Each inner marker lies midway between the adjacent joint anchors.
4. `dynamics/raw.txt` stores ten XYZ positions per row in metres. `reference.npz` in the same directory contains estimated positions in millimetres and segment boundaries. `charts.py` computes the signed mean XYZ offset and the 3D root-mean-square distance over markers 2–9. The highlighted intervals indicate simulated moving-end height above 210 mm. The per-take summaries skip the reset frame. All frames appear in the chart. The released numerical replay has a 3D RMS distance of 8.9702 mm across all frames.
5. `arm_control.py` fits the visible arm using joint and image-space rate, acceleration and jerk penalties. It uses `arm_pose.npy` for the initial pose observations, `tracking.npz` for gripper locations and `cable.json` for projected coordinates and angle estimates. This is a kinematic reconstruction of the visible links. No motor currents or hidden base dynamics were observed. The two camera fits and optical table are in `cameras.py` and `table.json`. The procedural meshes, lighting and depth buffer are in `lab.py` and `raster.cpp`.

## Optional calibration experiments

The delivered parameters were calibrated on these seven takes. The fit uses `objective.csv`, estimated from the displayed reference error values, only while selecting gains and physical constants. Its columns are signed X, Y, Z and RMSE in millimetres. The final solver and renderer do not load this file. This measures fit on known motions. Use independent data to evaluate generalization.

With the Linux SDK configured, run the following in a working copy to repeat the offline search. It runs many independent solves and writes scratch files. Numerical changes can alter the winning parameter sets.

```sh
cd dynamics
sh build.sh
export OPENBLAS_NUM_THREADS=1
./angular observed.txt first.txt 1 1.0 0.0012 7 24
python3 tune.py
python3 search.py 52 16
python3 refine_stage2.py search194.json 17 16 id1
python3 refine_stage2.py id1.json 14 20 id2
python3 refine_stage3.py id2.json 10 20 id3
python3 refine.py id3.json 11 20 id4
python3 joint_search.py id4.json 7 20 id5
python3 simulate.py id5.json candidate 20
```

The last command writes `candidate.json` and `candidate.txt`. Keep the shipped parameters for the release render. For a new fit, copy `candidate.json` to `parameters.json` in that working copy and run `python3 simulate.py` to update the replay and manifest together.

For measurement research only, `cable_track.py`, `dynamics/observe.py`, `cameras.py` and `fit_pose.py` each take a separately supplied calibration video as their first argument. They expect the original 1,650-frame panel layout. Run them in that order in a scratch copy from the case directory. Afterwards `python3 dynamics/prepare_controls.py` exports the boundary input. The optional pose estimator adapts the image fit to the current rasterizer and writes `estimated_pose.npy`. It can converge to a different initialization. The final film uses the supplied `arm_pose.npy` observations.

