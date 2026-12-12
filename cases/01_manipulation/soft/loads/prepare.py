"""Extract jaw commands and mouth widths. There are no post-release pose targets."""
import importlib.util
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
SOFT = HERE.parent
sys.path.insert(0,str(SOFT))
sys.dont_write_bytecode = True


def smooth(frame, first, last):
    s = np.clip((frame - first) / (last - first), 0, 1)
    return s * s * (3 - 2 * s)


def controls():
    spec = importlib.util.spec_from_file_location("zippers", SOFT / "zippers.py")
    z = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(z)
    rails = json.loads((SOFT / "zippers.json").read_text())
    for n, tag, f0 in [(1, "bag", 0), (9, "zip", 2528)]:
        # Reuse the calibrated jaw path and solve only for the rail sample abscissae.
        ts, commands = z.calibrated(n, 360)
        rows = np.asarray(rails[tag], dtype=float)
        frames = np.arange(len(rows)) + f0
        if n == 1:
            hand = commands[::12, 1, :].copy()
            hand[:, 1] -= .034
            # Command the wrist in its tool frame. The open fingers approach
            # the cap while the vial stands on the 6.5 mm dock. Move up only
            # after a closing stroke and a dwell. Transfer above the handle.
            hand[:, 1] = np.maximum(.073, hand[:, 1])
            rise = smooth(frames, 196., 211.)
            approach = 1 - smooth(frames, 181.8, 192.)
            hand[frames<=211,1] = (.0445 + .352 * rise + .281 * approach)[frames<=211]
            carry = smooth(frames, 207, 215) - smooth(frames, 219, 230)
            hand[:, 1] += .032*carry
            hand[:, 0] = -.157 + (hand[:,0]+.157)*smooth(frames, 201, 216)
            hand[:, 2] = -.2098 + (hand[:,2]+.2098)*smooth(frames, 206, 217)
            # Lift out vertically before leaving the slot. This is the tool
            # command only. A released, dropped or missed vial remains free.
            hand[:, 1] += .39*smooth(frames, 276, 289)
            hand[:, 0] += .44*smooth(frames, 293, 334)
            hand[:, 2] += .11*smooth(frames, 294, 332)
            tilt = (.615 * smooth(frames, 210, 226) - .06) * (
                smooth(frames, 204.9, 229.2) - smooth(frames, 252.3, 270.6)
            ) * (1 - smooth(frames, 251.7, 266.7))
            # Convert from the display base pivot to a local centre 38 mm above the base.
            hand[:, 0] -= .038 * np.sin(tilt)
            hand[:, 1] += .038 * (np.cos(tilt) - 1)
            path = commands[ts < 9, 0]
            arc = np.r_[0., np.linalg.norm(np.diff(path, axis=0), axis=1).cumsum()]
            nodes = np.interp((np.arange(51) + .5) * arc[-1] / 51, arc, path[:, 0])
            centre, radius = z.TARGET_X, .018
            assert abs(hand[270, 0] - centre) < .0001
        else:
            # One time-scale, time offset and stroke calibration, fitted to the external
            # edges of the gripped hexagon. Keep the shape of the existing actuator ramp.
            y = commands[::12, 0, 1][38:74]
            q = np.interp(frames, np.linspace(2563.16, 2602.47, len(y)), (y-y[-1]) / (y[0]-y[-1]))
            hand = np.zeros((len(frames), 3))
            hand[:, 0] = .0184
            hand[:, 1] = .0417 + (.2728 - .0417) * q
            tilt = np.zeros_like(q)
            nodes = np.linspace(-.104, .102, 23)
            centre, radius = hand[0, 0], .016
        local = np.abs(nodes - centre) < radius
        assert local.any()
        half_gap = rows[:, 5:][:, local].min(axis=1)
        assert np.all(half_gap > 0)
        for frame, xyz, angle, gap in zip(frames, hand, tilt, half_gap):
            yield "%d %d %.9f %.9f %.9f %.9f %.9f" % (n, frame, *xyz, angle, gap)


if __name__ == "__main__":
    data = list(controls())
    assert len(data) == 523 + 278
    (HERE / "drive.txt").write_text("\n".join(data) + "\n")
    print("Wrote", len(data), "jaw / local half-opening samples to drive.txt")
