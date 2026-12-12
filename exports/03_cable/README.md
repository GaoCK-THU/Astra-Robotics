# Cable calibration trajectories

The seven takes contain 1,650 frames at 25 Hz. Join the CSV files on `frame` (0–1649). Each `segment` (1–7) restarts at `relative_s = 0`. Compute velocities within each take to avoid crossing a reset.

| File | Contents |
| --- | --- |
| [arm.csv](arm.csv) | Five fitted arm angles, smoothed tool angle and elbow bend in radians. The last six columns locate the moving tool centre point (TCP) and fixed clamp in mm. |
| [markers.csv](markers.csv) | One row per frame and marker. `sim` is the simulation and `ref` is the video-derived estimate. Marker 1 is the TCP and 10 is the clamp. |
| [trace.csv](trace.csv) | Signed mean offset (simulation minus reference) and root mean square 3D distance over markers 2–9, in mm. |
| [statistics.json](statistics.json) | Per-take RMS and maximum frame RMS. Each range excludes its upper bound. Only frames with `score_frame = 1` contribute, skipping each reset. |
| [continuous_control.npz](continuous_control.npz) | Full-precision arm fit, endpoint inputs, camera parameters and render landmarks from [film.py](../../cases/03_cable/film.py). |

CSV positions use the chart axes (Y up). The NumPy archive keeps `tcp_mm` and `base_mm` in solver coordinates. The latter is the cable clamp. [export.py](export.py) applies the same rigid transform as [charts.py](../../cases/03_cable/charts.py) to those points and the simulated and reference markers. In the archive, `*_uv` and `grip` use full-frame pixels, and `*_scene` uses local renderer units. The left view includes only the first two entries of `joint_labels`.

The arm angles describe [reconstructed visible links](../../cases/03_cable/arm_control.py). They do not encode hardware commands. The cable model was calibrated on these takes. Including all seven reset frames, the marker RMS is **8.9702 mm**.

Run `python export.py` here with NumPy to check the tables against the arm archive and the [numerical replay](../../cases/03_cable/dynamics). To export new tables after a [full render](../../cases/03_cable/README.md), run `python export.py --sidecars ../../cases/03_cable --out rebuilt`.

## Import a cable frame

Open [cable_0725.glb](cable_0725.glb) in a glTF 2.0 viewer. Frame 725 shows the sagging cable in take 3. To export multiple frames as separate files, run `python geometry.py 0 725 1250 1649 --out models` here.

The script joins all ten simulated points in `markers.csv` with nine straight cylinders in metres, Y up. Orange marks the moving end, teal the clamp and white the eight interior points. The [physics model](../../cases/03_cable/dynamics/cable.cpp) supplies the 4.5 mm radius and the 43 g/m density recorded in scene metadata. The 7 mm marker radius is a display choice. These meshes visualize a sampled centreline. They contain no original CAD or manufacturer specifications.
