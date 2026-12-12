"""Compare the vial transfer with a replay of the same commands with open pads."""
import argparse

import numpy as np

from export import read


HZ = 1440
RELEASE = 274.61
CAP_RADIUS = .0158
DOCK = np.array([-.157, .0445, -.2098])


def vial(path):
    rows = read(path)["bag"]
    steps = np.arange(522 * (HZ // 30) + 1)
    np.testing.assert_allclose(rows[:, 1], steps * 30 / HZ, rtol=0, atol=1e-6)
    np.testing.assert_allclose(rows[:, 2], steps / HZ, rtol=0, atol=1e-8)
    return rows


def on_dock(rows):
    drift = np.linalg.norm(rows[:, 3:6] - DOCK, axis=1)
    assert drift.max() < .0001, "vial moved on the dock"
    assert np.linalg.norm(rows[:, 10:13], axis=1).max() < .005, "unexpected launch"
    assert np.linalg.norm(rows[:, 6:9], axis=1).max() < .005, "vial rotated on the dock"
    return drift.max()


def check(chosen, miss):
    f = chosen[:, 1]
    on_dock(chosen[f < 196])
    assert np.all(miss[:, 22] > CAP_RADIUS), "control pads closed on the cap"
    assert not np.any(miss[:, 20]) and not np.any(miss[:, 23:26]), "open pads exerted force"
    assert miss[(f > 210) & (f < 220), 26].max() > .30, "control wrist did not depart"
    drift = on_dock(miss)

    half, minus, plus, shear, slip = chosen[:, 22:27].T
    held = (minus > 0) & (plus > 0)
    assert np.array_equal(held, chosen[:, 20]), "held flag disagrees with pad forces"
    edges = np.flatnonzero(np.diff(held)) + 1
    assert len(edges) == 2 and not held[0], "expected one uninterrupted bilateral grip"
    start, release = edges
    assert 194 <= f[start] <= 195, "grip must precede lift"
    assert RELEASE < f[release] <= RELEASE + 30 / HZ, "release missed its physics step"
    assert np.all(half[held] < CAP_RADIUS) and np.all(half[release:] >= CAP_RADIUS)
    assert not np.any(chosen[~held, 23:26]), "pad forces outside grip"
    assert np.all((shear >= 0) & (shear <= 2 * .72 * np.minimum(minus, plus) + 1e-5)), \
        "tangential load exceeds the weaker pad's friction limit"
    peak_slip = slip[held].max()
    assert np.all(slip[held] >= 0) and peak_slip < .001, "grip slipped by 1 mm or more"
    assert chosen[held, 4].max() > .38, "vial failed to clear the bag mouth"

    # During unsupported carry, only pad shear and gravity act in the XY plane.
    carry = (f[1:] >= 197) & held[1:]
    accel = np.diff(chosen[:, 10:12], axis=0) * HZ
    force = .049 * np.linalg.norm(accel + [0., 9.81], axis=1)
    np.testing.assert_allclose(shear[1:][carry], force[carry], atol=.002, rtol=0,
                               err_msg="vial acceleration disagrees with pad shear")

    hits = np.flatnonzero(chosen[:, 16] > 1e-6)
    assert len(hits) and 276 < f[hits[0]] < 278, "missing or mistimed liner impact"
    impact = hits[0]
    assert not np.any(chosen[f >= 197, 17:19] > 1e-6), "unexpected lip or dock contact"
    flight = chosen[release - 1:impact]
    np.testing.assert_allclose(np.diff(flight[:, 11]) * HZ, -9.81, atol=.01, rtol=0,
                               err_msg="released vial did not fall freely")
    np.testing.assert_allclose(np.diff(flight[:, 3:6], axis=0), flight[1:, 10:13] / HZ,
                               atol=1e-6, rtol=0, err_msg="pose jump in free fall")
    assert chosen[impact - 1, 11] < -.8 and chosen[impact, 11] > .1, "missing rebound"
    # The liner surface is 34 mm above the table and the origin is 38 mm above the foot.
    rest = chosen[f >= 300]
    assert np.all(rest[:, 21] == 1), "vial did not settle"
    assert np.linalg.norm(rest[:, 3:6] - [-.058, .072, 0.], axis=1).max() < .002, \
        "vial did not settle on the liner"
    print(f"Vial grip {f[start]:.5f} to {f[release]:.5f}, impact {f[impact]:.5f}, "
          f"peak slip {peak_slip*1000:.3f} mm, open-pad drift {drift*1000:.3f} mm")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("chosen")
    parser.add_argument("miss")
    args = parser.parse_args()
    check(vial(args.chosen), vial(args.miss))
