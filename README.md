# Astra · From video to simulation

Open [index.html](index.html) in a browser after unzipping the folder. Choose a chapter to find its preview, 3D files and motion data. Use the [offline 3D viewer](viewer.html) to inspect a GLB file from the exports folder. The percussion player can jump to any of the 59 simulated strikes.

These three reconstructions started from public robotics demonstrations. Video observations informed scene layout, timing, camera placement and motion targets. We used fitted controllers, procedural geometry, public robot meshes and numerical simulation to rebuild the scenes. Some motions are prescribed. The forces, cable positions and sound describe the reconstructed systems. The package provides the resulting scenes and tools for reproducing them. It includes neither a general video-to-3D model nor the original creator’s project files.

## Find an asset

| Collection | What you can reuse |
| --- | --- |
| [Object and fixture models](exports/workcell_meshes/README.md) · [Panda](exports/robot/README.md) | 16 static GLB snapshots of the nine tasks and one articulated robot in a saved pose. The source files generate the detailed materials and cameras. |
| [Manipulation motion](exports/01_manipulation/README.md) · [Fluids](exports/fluids/README.md) | 11 numerical runs, a frame map and losslessly packed pouring surfaces. Export any of the 877 local frames to OBJ. |
| [Animated percussion rig](exports/drum_meshes/README.md) · [Signals and audio](exports/02_percussion/README.md) | A 28-second GLB with moving sticks, arms and pedal. Align the stereo WAV at time zero. Use the simulation renderer for drumhead motion, vibration and pressure displays. |
| [Cable calibration](exports/03_cable/README.md) | Seven takes, 16,500 marker rows, arm angles, target estimates and error curves. Export the simulated cable in any frame as a GLB. |

The [asset index](assets.json) connects all 23 chapters to local files. The separate comparison reel starts with an eight-second introduction. Its case start times are 00:08.000, 01:41.533 and 02:09.533. Each case has its own clock starting at zero. The comparison reel is outside this source archive. Its audio defaults to the simulation. A compatible player can select the reference track.

## Reconstructed renders

| Case and guide | Output filename | Duration | Rate | What to look for |
| --- | --- | ---: | ---: | --- |
| [01 · Manipulation](cases/01_manipulation/README.md) | `01-Manipulation.mp4` | 93.53 s | 30 fps | Nine workcell scenes, including bag closures, pouring and flexible assembly |
| [02 · Percussion](cases/02_percussion/README.md) | `02-Percussion.mp4` | 28.00 s | 60 fps | Two arms, a kick pedal, 59 contacts, pressure and vibration plots, stereo simulation audio |
| [03 · Cable calibration](cases/03_cable/README.md) | `03-Cable-Calibration.mp4` | 66.00 s | 25 fps | Seven trials with a simulated cable, a reconstructed lab view and per-frame marker errors |

The three case renderers produce independent 1280 × 720 videos. Cases 01 and 03 are silent. In a player with chapter support, choose **Bottle opening and pouring**, **Hi-hat sequence** or one of the seven trials to jump to that section. [The frame index](chapters.csv) works in players without chapter support.

## Quick start

Use an unpacked, writable copy on macOS or Linux. Start in the directory containing this file. A C++17 compiler and Python 3.12 are required. Run the integrity check before modifying the files.

```sh
python3 verify.py
python3.12 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
bash smoke.sh
```

The smoke test solves six workcell configurations, tests flexible mechanisms and the bottle controller, integrates the first drum strike, reconstructs all cable inputs and checks the plotted values. It also renders three cable frames. These checks use the CPU. For the optional training workflow see [Stroke policy](cases/02_percussion/training/README.md).

## Replay the saved runs

With the rendering dependencies described below installed, use these commands at the project root. This path reads the saved geometry and signals, including the final manipulation workcell cache and percussion motion. The first command restores about 206 MB of liquid surface data into a new directory. Reuse that directory for later renders. The commands need no new training or GPU particle solve.

```sh
python exports/fluids/replay.py --out build/liquid
LIQUID_DIR="$PWD/build/liquid" bash cases/01_manipulation/run.sh render
sh cases/02_percussion/run.sh render
sh cases/03_cable/run.sh render
```

The [simulation inputs](cases/01_manipulation/README.md), [percussion controller](cases/02_percussion/README.md) and [cable assumptions](cases/03_cable/README.md) describe what each system solves. Run individual stages in a fresh copy if you intend to change the physics. Use a fresh shell for new solves so that cached render paths do not override new results.

## Recompute the videos

Install FFmpeg with libx264. The 3D browser renderers also use Node.js, Playwright, esbuild and a Chrome browser with WebGL 2 and WebCodecs H.264 encoding. Install the Node packages at the project root with `npm install`. Set `CHROME` to a local browser executable if automatic detection fails. The manipulation renderer uses the regular and bold DejaVu Sans fonts. Use the case guides for host-specific settings.

| Command from the project root | Required environment |
| --- | --- |
| `bash cases/01_manipulation/run.sh all` | Linux, GPU-enabled PhysX 5.6.1, CUDA, browser renderer |
| `sh cases/02_percussion/run.sh all` | MuJoCo 3.4.0, C++17 and the browser renderer. The saved controller runs on CPU. |
| `sh cases/03_cable/run.sh render` | CPU and the bundled numerical replay. Run `sh cases/03_cable/run.sh simulate` first to recompute the dynamics on Linux with PhysX 5.6.1. |

Most stages replace generated data in their own directory. Keep a clean copy of the archive. Rebuild on separate hosts if necessary. The case guides describe how to move results between hosts. Once rendered, add titles and chapter markers without re-encoding.

```sh
python package_videos.py renders
```

For a single case, use `python package_videos.py renders --case 2`. An alternate render path can be supplied with `--input`. Use a fresh output directory. The command refuses to overwrite a finished file.

## What the checks establish

[Release checksums](videos.sha256) identify the three standalone simulation MP4 files. If you have those files, use `python verify.py --videos renders` to compare them. Use `python verify.py` for the source archive alone. The three independent renders contain 6,136 decoded frames. The master audio is the output of the percussion model. No reference soundtrack or comparison frames are included.

The release uses the final numerical runs and newly rendered English views. The CPU checks were repeated during packaging. The full GPU liquid solve, Linux cable solve and model training were not repeated for this export. The numerical inputs came from calibrated controllers and indirect observations. Simulated forces, material properties and acoustics are estimates. Read each case guide for the model assumptions. Hardware, compilers, fonts and GPU arithmetic can change the result of a rebuild. Compare physical quantities and timing using the case checks.

## Reuse

The [MIT license](LICENSE) covers the original project code, documentation and original generated assets and data. The Panda geometry and bundled libraries retain their respective licenses. The [third-party notices](THIRD_PARTY.md) describe the bundled rendering library and robot assets. The source archive contains no proprietary simulator binaries, reference films, personal configuration or cloud credentials.
