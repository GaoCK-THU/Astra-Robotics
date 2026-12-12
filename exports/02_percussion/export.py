"""Extract public numeric measurements from a completed percussion run."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import wave

import numpy as np

HANDS = ("R", "L", "kick")
VOICES = ("ride", "snare", "floor", "hat", "kick")
CHANNELS = ("hand instrument forceN tipDepthM tipSpeedMS deflectionM surfaceSpeedMS "
            "wireForceN wireCount wristNm tipX tipY tipZ gapSpeedMS energyJ").split()
RATE = 192000


def save(path, **arrays):
    if not all(a.dtype.kind in "iuf" and np.isfinite(a).all() for a in arrays.values()):
        raise ValueError("Invalid numeric data")
    np.savez_compressed(path, **arrays)


def export(src, out):
    with np.load(src / "simulation.npz", allow_pickle=False) as run:
        state, poses = run["trajectory"], run["frames"]
        steps, c = run["steps"], run["contactData"]
        if (int(run["controlHz"]), int(run["contactRate"])) != (500, RATE):
            raise ValueError("Unexpected simulation rate")
        if state.shape != (14000, 68) or poses.shape != (1680, 23) or run["columns"].tolist() != CHANNELS:
            raise ValueError("Unexpected simulation layout")
        np.testing.assert_array_equal(state[::25, :23], poses[::3])
    traces = dict(zip(CHANNELS, c.T))
    for key in ("hand", "instrument", "wireCount"):
        as_int = traces[key].astype("u1")
        np.testing.assert_array_equal(as_int, traces[key])
        traces[key] = as_int

    results = json.loads((src / "validation.json").read_text(encoding="utf-8"))
    events = results["events"]
    if len(events) != 59 or len({e["group"] for e in events}) != 26:
        raise ValueError("Expected the final 26-group score")
    with wave.open(str(src / "room.wav"), "rb") as audio:
        if audio.getparams()[:4] != (2, 2, 48000, 1344000):
            raise ValueError("Unexpected stereo format")
        raw = audio.readframes(1344000)
    if hashlib.sha256(raw).hexdigest() != results["audio"]["pcmSha256"]:
        raise ValueError("Audio and simulation are from different runs")
    pcm = np.frombuffer(raw, dtype="<i2").reshape(-1, 2)
    rms = np.sqrt(np.mean((pcm.reshape(1680, 800, 2) / 32768.) ** 2, axis=1))
    peaks = np.zeros((1680, 5))
    np.maximum.at(peaks, (steps // 3200, traces["instrument"]), traces["forceN"])

    # Assign each retained solver sample to its scored strike. Small loads
    # below the event threshold keep ID 0, preserving the release tails.
    strike = np.zeros(len(c), "u1")
    for i, event in enumerate(events, 1):
        keep = ((traces["hand"] == HANDS.index(event["hand"])) &
                (traces["instrument"] == VOICES.index(event["instrument"])) &
                (abs(steps / RATE - event["cueS"]) <= .05) & (traces["forceN"] > .001))
        if strike[keep].any():
            raise ValueError("Overlapping strike assignments")
        strike[keep] = i
        f = traces["forceN"][keep].astype(float)
        np.testing.assert_allclose([f.max(), f.sum() / RATE], [event["peakN"], event["impulseNs"]], rtol=1e-6)
        np.testing.assert_allclose(steps[keep][[0, -1]] / RATE, [event["timeS"], event["lastS"]], atol=1e-10, rtol=0)
    np.testing.assert_array_equal(strike > 0, traces["forceN"] > .001)

    config = json.loads((src / "intervention.json").read_text(encoding="utf-8"))
    with np.load(src / "intervention.npz", allow_pickle=False) as test:
        loads = np.stack([test[k + "_forceN"] for k in ("nominal", "perturbed")])
        pressure = np.stack([test[k + "_micPa"] for k in ("nominal", "perturbed")])
        pads = np.stack([test[k + "_padN"] for k in ("nominal", "perturbed")])
    np.testing.assert_allclose(loads.sum(axis=1) / RATE, config["impulseNs"])
    np.testing.assert_array_equal(np.rint(pressure[0] * .035 * 32767), pcm[136176:141936])
    out.mkdir(exist_ok=True, parents=True)
    save(out / "trajectory.npz", qpos=state[:, :23].astype("f4"), qvel=state[:, 23:41].astype("f4"),
         command_Nm=state[:, 41:59].astype("f4"), tips_m=state[:, 59:].reshape(-1, 3, 3).astype("f4"),
         frame_qpos=poses)
    save(out / "loads.npz", step=steps, strike=strike, **traces)
    save(out / "preload.npz", preload_N=np.array([config["nominalN"], config["perturbedN"]]),
         force_N=loads, mic_Pa=pressure, pads_N=pads)
    with wave.open(str(out / "room.wav"), "wb") as audio:
        audio.setparams((2, 2, 48000, 0, "NONE", "uncompressed"))
        audio.writeframes(raw)
    fields = "group hand instrument cueS timeS lastS speedMS peakN impulseNs peakDeflectionMm peakWristNm".split()
    with (out / "contacts.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["strike", *fields, "firstStep", "audioSample", "responseFrame"])
        for i, event in enumerate(events, 1):
            t = round(event["timeS"] * RATE)
            w.writerow([i, *(event[k] for k in fields), t, t // 4, (t + 3199) // 3200])
    with (out / "frames.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["frame", "timeS", "audioSample", *(k + "PeakN" for k in VOICES), "rmsL", "rmsR"])
        for i in range(1680):
            w.writerow([i, f"{i / 60:.9f}", 800 * i, *(f"{x:.9g}" for x in (*peaks[i], *rms[i]))])
    print(f"Exported {len(events)} strikes and {len(steps)} loaded samples.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("coupled", type=Path, help="Solver output directory")
    parser.add_argument("destination", type=Path, help="Directory for the regenerated measurements")
    args = parser.parse_args()
    export(args.coupled, args.destination)
