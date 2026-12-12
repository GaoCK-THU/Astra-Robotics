# Dual-arm percussion · 28 seconds

These are outputs of the [final simulation](../../cases/02_percussion/README.md). The run includes 59 strikes in 26 groups, including 11 hi-hat strokes. All times start at zero. The forces, rigid grip and room acoustics are model estimates. The data have no hardware calibration.

## Follow one strike

In `contacts.csv`, strike 2 is the first left-hand snare hit. Its force peaks at 18.593 N. Run this example here with NumPy to recover its impulse and locate the corresponding video and audio intervals.

```python
import numpy as np

with np.load("loads.npz", allow_pickle=False) as data:
    hit = data["strike"] == 2
    step = int(data["step"][hit][0])
    print(data["forceN"][hit].sum(dtype=float) / 192000)  # 0.42088 N·s
    print(step // 3200, step // 4)  # frame 170, stereo sample 136650
```

- **contacts.csv** gives one row per strike in score order. `cueS` is the target. `timeS` and `lastS` bound loads above 0.001 N within 50 ms of the cue. Times are seconds, speed is inward m/s at onset, deflection is mm and torque is N·m. `firstStep` and `audioSample` identify onset and the containing stereo sample interval. `responseFrame` is the first frame timestamp at or after onset, 171 in this example.
- **frames.csv** links each 60 Hz frame to 800 stereo samples. Each row gives the peak force in N per instrument and the left and right RMS levels relative to digital full scale over the same interval.
- **room.wav** contains the simulated microphone mix before video encoding, 48 kHz stereo, signed 16-bit PCM. The solver multiplies pressure in Pa by 0.035 × 32767 and rounds. Propagation and reflections delay sound after contact. Simultaneous strikes share this mix.

## Numeric arrays

**trajectory.npz** stores 14,000 simulated states at 500 Hz in float32. Joint order follows [player.xml](../../cases/02_percussion/training/player.xml). The order is waist, right shoulder, right elbow, right wrist, left shoulder, left elbow, left wrist, pedal. In `qpos` each ball joint uses a local quaternion (w, x, y, z), each hinge uses radians. The 18 columns of `qvel` and `command_Nm` give angular velocities in rad/s and controller torques in N·m before contact reactions. `tips_m` contains world XYZ positions in metres, Y up, for right stick, left stick and mallet. `frame_qpos` preserves all 1,680 video poses in float64 at 60 Hz.

**loads.npz** records solver samples above 0.000001 N. Divide `step` by 192000 for seconds. Several tools can load at the same step. `strike` links to the CSV, with 0 reserved for subthreshold loads. Codes start at 0 in the following orders.

| Arrays | Meaning |
| --- | --- |
| hand | 0 right, 1 left, 2 kick pedal |
| instrument | 0 ride, 1 snare, 2 floor tom, 3 hi-hat, 4 kick |
| forceN, wireForceN, wireCount | Normal force and total snare wire force in N, plus count of touching wires |
| wristNm, energyJ | Wrist torque magnitude or signed pedal torque in N·m, instrument energy in J |
| tipX, tipY, tipZ, tipDepthM, deflectionM | World XYZ, inward depth from rest surface and surface displacement in metres |
| tipSpeedMS, surfaceSpeedMS, gapSpeedMS | Inward tip, surface and relative closing speeds in m/s |

**preload.npz** compares the first snare strike with the left stroke preload reduced by 25%. The first axis selects nominal or reduced preload in `preload_N`. Each trace lasts 120 ms. `force_N` (192 kHz, above 0.001 N) and stereo `mic_Pa` (48 kHz) start at 2.837 s. Four grip sensors in `pads_N` (24 kHz) start at 2 + 5/6 s. Impulse falls from 0.42088 to 0.32728 N·s.

## Regenerate

After running the case's simulation, use NumPy and the standard library from this directory. The exporter checks the pose alignment, every strike's timing, peak force and impulse, and the audio against the run.

```sh
python3 export.py ../../cases/02_percussion/coupled rebuilt
```
