# Manipulation trajectories

Eleven numeric runs cover the nine scenes in the 30 fps manipulation video. The files contain simulated motion, controller inputs and model readings from the completed runs. Forces and material responses are estimates. The [case guide](../../cases/01_manipulation/README.md) explains the assumptions and solver requirements.

## Read a video frame

Use Python 3 and NumPy in this directory. The following example retrieves both hose variants at video frame 2350. It reads the tip radius from the model geometry and the stop gap from the faster sensor series.

```python
import csv
import numpy as np

with open("timeline.csv", newline="") as f:
    for row in csv.DictReader(f):
        if int(row["video_frame"]) != 2350:
            continue
        p, s = int(row["pose_index"]), int(row["sample_index"])
        with np.load(row["run"] + ".npz", allow_pickle=False) as run:
            radius_mm = 1000 * run["nodes_m"][p, 0, 1]
            print(row["run"], radius_mm, run["stop_gap_mm"][s])
```

Each row of [timeline.csv](timeline.csv) links a zero-based video frame to one visible run. Frames in split views have two rows. Variant A is on the left and B on the right. The 3,160 rows span 2,806 video frames. The video clock is `video_s`. The local simulation clock `sim_s` starts at zero in each scene. Holds repeat a sample. Scenes 5–8 play at 0.75× speed. All array indices start at zero.

| Run | Video frames, inclusive | Pose samples | Faster or equal rate samples |
| --- | --- | --- | --- |
| 01_travel | 0–522 | 523 at 30 Hz | 25,057 at 1,440 Hz |
| 02_bottle | 523–1399 | 877 at 30 Hz | 7,016 at 240 Hz |
| 03_gantry | 1400–1615 | 216 at 30 Hz | 216 at 30 Hz |
| 04_routing | 1616–1861 | 211 at 30 Hz | 841 at 120 Hz |
| 05_cloth_a, 05_cloth_b | 1862–2068 | 171 at 40 Hz | 511 at 120 Hz |
| 06_ring | 2069–2225 | 121 at 40 Hz | 361 at 120 Hz |
| 07_hose_a, 07_hose_b | 2226–2372 | 111 at 40 Hz | 331 at 120 Hz |
| 08_connector | 2373–2527 | 119 at 40 Hz | 3,541 at 1,200 Hz |
| 09_seal | 2528–2805 | 278 at 30 Hz | 13,297 at 1,440 Hz |

Use `pose_index` for arrays whose first dimension matches `pose_time_s` and `sample_index` for those matching `time_s`. Both time vectors are in seconds. These are export rates. The internal solver can take several steps between samples. Use the original time arrays for integration or velocity calculations to avoid repeated frames.

## Field guide

Spatial coordinates use scene-local XYZ in metres with Y up unless noted. A pose ending in `xyz_xyzw` contains a position followed by quaternion components in x, y, z, w order. Suffixes give units. Strain and compression are fractions unless marked `pct`. Flags are Boolean or numeric 0/1.

- **Travel bag and zip-seal bag.** At 30 Hz, `driver_m` commands the slider, `slider_m` reports its solved travel, `speed_mps` and `motor_force_N` describe the drive, and `rails_m` gives two rails at 51 or 23 sites. Each site has one `closed` flag. `jaw_xyz_rz` is the prescribed payload gripper centre and Z rotation in radians. The 1,440 Hz arrays include the rigid body origin, velocities, per-step contact impulses in N·s, minimum separation clamped at zero from above, and sleep state. For the vial, the display pivot lies 38 mm below the origin along local Y. Its `held` flag requires both pads to carry load. Pad half-gap, normal forces, shear magnitude and tangential offset are recorded. For the nut, `held` marks the commanded holding interval. The seal rails stop at the last displayed pose.
- **Bottle.** The 30 Hz lip position, sine and cosine of tilt and four volume buckets come from a 600 Hz particle run. Recover tilt with `np.arctan2(sin_tilt, cos_tilt)`. The liquid total is 345 mL. The 240 Hz series tracks cap position, rotation, angular speed, drive torque, detachment and radial displacement at 96 nodes in one bottle section. It includes seven steps after the last displayed sample. The fluid boundary is rigid and prescribed. The wall solution is separate.
- **Gantry.** Node positions and velocities follow the 29-point cable from anchor to carriage. The motor target, spring reaction magnitude, 28 segment strains, sag and peak tensile strain per sample come from a 240 Hz rod solve.
- **Routing, cloth, ring and hose.** Commands and scalar signals are sampled at 120 Hz. `command_m` is the tool request per arm. `jaw_half_m` sets the finger offset. The slower series contains inverse kinematics targets, `link_xyz_xyzw` with shape (poses, arms, 11, 7) and workpiece geometry. Link order is base, seven arm links, hand and two fingers. Poses are kinematic estimates with no joint load feedback. The ring uses one arm. Its inverse kinematics target follows the solved sleeve 125 mm above it.
  - Routing has 65 ordered cable nodes. Guide forces are averaged over the sampling interval. Valid contact uses distance, bearing and load. The reel adjusts rest length to track commanded pretension.
  - Cloth has 403 nodes. Reshape a pose to (13, 31, 3) for rows along Z and columns along X. `contact_pct` uses triangle weights from vertices within the 2 mm contact threshold. `hemisphere_pct` measures angular coverage.
  - Ring nodes 0–47 form a closed loop. Node 48 tracks the sleeve. `first_seat_s` stays at −1 until all sections enter the groove.
  - Hose nodes represent 121 axisymmetric cuffs in tip-first order. The three entries are axial position, inner radius and a zero placeholder. The two runs vary grip spacing. `peak_released_gap_mm` tracks the largest stop gap since release.
- **Connector.** At 1,200 Hz the series tracks mean depth, individual edge depths and heights relative to the entry, yaw, latch angle, pull load and lock engagement. The 40 Hz pose times select every thirtieth solver sample.

## Check or reproduce

Run `python3 export.py` here to check the frame map, array types, finite values, sample timing, quaternion norms, liquid balance and selected contacts. NumPy is the only dependency for this check.

To export a new simulation, use a writable copy of the project and follow the [physics setup](../../cases/01_manipulation/README.md). From the project root, run the commands below. The first command rebuilds the case outputs and requires the GPU fluid solver. The second command reads completed results and writes a new directory.

```sh
bash cases/01_manipulation/run.sh physics
python3 exports/01_manipulation/export.py --build rebuilt-manipulation
```

For an existing completed case, pass `--case` with the directory containing `assembly` and `soft`. The exporter reads `assembly/active.json`, the soft mechanism arrays in `soft/raw`, `soft/loads/chosen.csv` and the matching state, lock, zipper, connector, volume and payload snapshots. It checks saved poses against those snapshots. Keep all inputs from the same run. Rebuilding on different hardware may change the numerical results.
