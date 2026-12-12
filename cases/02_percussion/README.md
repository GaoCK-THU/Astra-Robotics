# 02 · Dual-arm percussion

A 28-second performance with two sticks, a kick pedal and five instruments. The output is `02.mp4`, with 1,680 frames at 1280 × 720 and 60 fps, plus 48 kHz stereo audio.

## Replay the saved performance

Use `sh run.sh render` here after installing the rendering dependencies. The archived `signals.json`, `coupled/motion.json` and `coupled/room.wav` contain the final inputs. See [trajectories](../../exports/02_percussion/README.md) for the numerical samples. A full run regenerates the raw solver outputs needed for `sh run.sh verify`.

## Rebuild the video

Run these commands from this directory in a writable copy. Keep the repository's `vendor` directory in place. Install the shared dependencies in the repository root first.

```sh
sh run.sh smoke
sh run.sh all
```

The smoke check compiles the solver, builds all 59 targets and integrates the first 2.971 seconds. The full command runs three stages in order. Each can also run separately.

| Command | Result |
| --- | --- |
| `sh run.sh simulate` | Integrate from rest, run the reduced-preload experiment and derive `signals.json` from the saved measurements. |
| `sh run.sh render` | Rebuild `02.mp4` from `signals.json`, `coupled/motion.json` and `coupled/room.wav`. |
| `sh run.sh verify` | Decode every frame, verify shot changes and audio alignment, then compare the plotted values with solver samples. |

After simulation, `sh render.sh 0 291 1194 1317` writes four preview images to `evidence`. The full run replaces generated files in this case directory. Allow at least 1 GB of writable working space. No recordings, remote services or training hardware are needed to render from the supplied controller.

### Runtime

- Python 3.12, NumPy, SciPy, MuJoCo 3.4.0, OpenCV and a C++17 compiler. The Python MuJoCo package provides the headers and shared library. Use `PYTHON` and `CXX` to select other executable paths.
- Node.js, Playwright, esbuild, FFmpeg and a browser supporting WebGL 2 and WebCodecs H.264 encoding. Set `CHROME` to the browser executable if needed. `ESBUILD` and `FFMPEG` also accept executable paths.
- The playback checks were exercised on macOS with NumPy 2.3.5, SciPy 1.18.1 and OpenCV 5.1.0. Browser rendering, floating-point libraries and hardware codecs can change pixel values and encoded hashes.

## How the performance works

1. **Set the targets.** The supplied `training/concert.npz` contains 14,000 rows of 500 Hz reference states, velocities, torques and tip positions for the base performance. `identify.py` and `hat_pattern.py` refine the first strike, right-arm recovery and eleven left-hand hi-hat strokes before integration. The final score has 26 groups containing 59 intended strikes. The target times are estimates from visible motion and audio cues.
2. **Solve contact.** `perform.py` calls `tuned_solver.py` to compile `live.cpp`. MuJoCo advances 18 joint degrees of freedom. The custom contact model in `modal.hpp` uses the instantaneous displacement and velocity of each striking surface. The controller reacts at 4 kHz. The solver integrates at 192 kHz for 5,376,000 steps. Each contact drives the instrument and returns a load to the arm or pedal.
3. **Generate audio.** The mechanical model uses 144 modes per instrument. `radiation.hpp` adds acoustic modes and `microphone.hpp` computes propagation, room reflections and stereo reception. A fixed sensitivity converts pressure to PCM. `coupled/room.wav` supplies the complete soundtrack.
4. **Render the measured state.** `scene.js` uses sampled joint states. `fields.js` and `dashboard.js` use measurements exported by `signals.py`. The acoustic cross-section in `transfer.py` displays a unit-acceleration response with phase sampled from the ride cymbal. It is distinct from the time-domain microphone waveform. The chart in `reference_force.csv` is reserved for calibration and error measurement.
5. **Check the result.** `coupled/contacts.csv` lists measured contact times and impulses. `coupled/validation.json` records the planned and matched strikes. `coupled/intervention.json` compares a 25% reduction in the first stroke's preload against the nominal run. `acceptance.json` checks contact forces, grip loads, physical poses and hi-hat onsets. `evidence/audio.json` checks both decoded audio channels against the synthesized samples.

The release run produced 12 ride strikes and 11 hi-hat strokes. The first snare impact peaked at 18.593 N, with an impulse of 0.420880 N·s. These are simulation results. Material parameters, room acoustics and wrist loading are estimates. The grip sensor zones observe loads while the stick remains rigidly held. Legs and fingers have no independent dynamics.

## Optional experiments

The optional policy code and data are in [training](training/README.md). The main rebuild uses the saved 500 Hz control inputs. To explore a new set of first-contact parameters, run `python3 optimize.py`. It starts from `prior.json` and writes `proposed.json`. The regular run continues to read `selected.json`. Changing settings can invalidate release-specific checks.
