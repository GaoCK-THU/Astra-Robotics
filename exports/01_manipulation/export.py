"""Package completed simulation outputs, or check the portable numeric files."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
CASE = HERE.parents[1] / "cases" / "01_manipulation"
CUTS = [0, 523, 1400, 1616, 1862, 2069, 2226, 2373, 2528, 2806]
NAMES = ["travel", "bottle", "gantry", "routing", "cloth", "ring", "hose", "connector", "seal"]
RUNS = {"40": "04_routing", "50": "05_cloth_a", "51": "05_cloth_b",
        "60": "06_ring", "70": "07_hose_a", "71": "07_hose_b"}
FIELDS = {
    4: "valid_guides peak_guide_N tension_N rest_length_m guide0_N guide1_N guide2_N penetration_m time_s pretension_N _",
    5: "hemisphere_pct contact_pct load_N centroid_x_m centroid_z_m min_y_m max_strain min_gap_m time_s _ released",
    6: "mean_tension_N pusher_load_N mean_radius_m mean_y_m sleeve_y_m seated_nodes min_gap_m peak_tension_N time_s stretch_pct first_seat_s",
    7: "stop_gap_mm grip_force_N tip_x_m max_radius_m max_compression normal_N peak_slip_m barbs_cleared time_s peak_released_gap_mm released"
}
POSE_COUNTS = {4: 211, 5: 171, 6: 121, 7: 111, 8: 119}
HEADER = ["video_frame", "video_s", "scene", "run", "pose_index", "sample_index", "sim_s"]


def timeline():
    """One row per on-screen run. Sample index addresses the fastest exported series."""
    for i, name in enumerate(NAMES):
        n = i + 1
        variants = [v for k, v in RUNS.items() if int(k[0]) == n] or [f"{n:02}_{name}"]
        step = {1: 48, 2: 8, 4: 4, 5: 3, 6: 3, 7: 3, 8: 30, 9: 48}.get(n, 1)
        for j, frame in enumerate(range(CUTS[i], CUTS[i+1])):
            p = min(max(0, j-12), POSE_COUNTS[n]-1) if n in POSE_COUNTS else j
            for run in variants:
                yield frame, frame/30, n, run, p, p*step, p/(40 if 5 <= n <= 8 else 30)


def columns(data, names):
    keys = names.split()
    if data.shape[1] != len(keys):
        raise ValueError(names)
    return {k: col for k, col in zip(keys, data.T) if k != "_"}


def read(path):
    return json.loads(path.read_text(encoding="utf8"))


def save(out, name, **values):
    for key, a in values.items():
        if a.dtype.kind not in "biuf" or not np.isfinite(a).all():
            raise ValueError(f"Invalid values in {name}/{key}")
    np.savez_compressed(out / (name + ".npz"), **values)


def assembly(src, out):
    active = read(src / "assembly/active.json")
    for k, name in RUNS.items():
        n = int(k[0])
        d = active[k]
        stats = np.asarray(d["stats"])
        arms = d["arms"]
        p = np.array([[f["p"] for f in arm["frames"]] for arm in arms]).transpose(1, 0, 2)
        links = np.array([[f["b"] for f in arm["frames"]] for arm in arms]).transpose(1, 0, 2, 3)
        tool = stats[:, 12:].reshape(-1, 2, 3)[:, :len(arms)]
        save(out, name, **columns(stats[:, :11], FIELDS[n]), jaw_half_m=stats[:, 11],
             command_m=tool, pose_time_s=stats[::d["stride"], 8],
             ik_target_m=p, link_xyz_xyzw=links, nodes_m=np.asarray(d["x"]))


def soft(src, out):
    root = src / "soft"
    def raw(name):
        return np.load(root / "raw" / name, allow_pickle=False)

    tracks = read(root / "loads/tracks.json")
    payload = np.loadtxt(root / "loads/chosen.csv", delimiter=",", skiprows=1)
    lock = read(root / "lock.json")
    zippers = read(root / "zippers.json")
    for i, tag, name in [(1, "bag", "01_travel"), (9, "zip", "09_seal")]:
        n = len(tracks[tag])
        a = payload[payload[:, 0] == i]
        # Compare renderer pivots to the integrated rigid-body origins.
        render = np.array(tracks[tag])
        np.testing.assert_array_equal(a[::48, 6:10], render[:, 3:])
        xyz = a[::48, 3:6].copy()
        if i == 1:
            q = render[:, 3:] / np.linalg.norm(render[:, 3:], axis=1, keepdims=True)
            v = np.array([0, -.038, 0])
            t = 2*np.cross(q[:, :3], v)
            xyz += v + q[:, 3:]*t + np.cross(q[:, :3], t)
            np.testing.assert_array_equal(a[::48, 22:], tracks["vialGrip"])
        np.testing.assert_allclose(xyz, render[:, :3], atol=1e-12, rtol=0)
        with raw(tag + ".npz") as z:
            np.testing.assert_array_equal(z["closed"][:n], lock[tag])
            rails = {field: z[field][:n] for field in
                     ("closed", "slider_m", "driver_m", "motor_force_N", "speed_mps")}
            rails["rails_m"] = z["rails"][:n]
            np.testing.assert_array_equal(rails["rails_m"][:, 0, :, 2], np.asarray(zippers[tag])[:, 5:])
            np.testing.assert_array_equal(rails["closed"].sum(1), np.asarray(zippers[tag])[:, 1])
        loads = columns(a[:, 16:22], "floor_Ns lip_Ns other_Ns min_sep_m held sleeping")
        if i == 1:
            loads.update(columns(a[:, 22:], "pad_half_m normal_minus_N normal_plus_N shear_N offset_m"))
        save(out, name, **rails, **loads, pose_time_s=a[::48, 2], time_s=a[:, 2],
             jaw_xyz_rz=np.asarray(tracks[tag + "Jaw"]), body_xyz_xyzw=a[:, 3:10],
             velocity_mps=a[:, 10:13], omega_radps=a[:, 13:16])

    state = read(root / "state.json")
    cap = raw("thread.npy")
    shell = raw("shell.npy")
    np.testing.assert_array_equal(cap[::8, 1:4], state["lid"])
    np.testing.assert_array_equal(cap[::8, 4], state["thread"])
    np.testing.assert_array_equal(shell[::8], state["dent"])
    volume = np.asarray(read(root / "volume.json"))
    save(out, "02_bottle", time_s=cap[:, 0]-cap[0, 0], pose_time_s=cap[::8, 0]-cap[0, 0],
         cap_center_m=cap[:, 1:4], shell_displacement_m=shell, lip_m=volume[:, 1:4],
         **columns(cap[:, 4:], "cap_angle_rad cap_speed_radps torque_Nm detached"),
         **columns(volume, "cup_mL _ _ _ sin_tilt cos_tilt bottle_mL airborne_mL spill_mL"))
    with raw("gantry.npz") as z:
        np.testing.assert_array_equal(z["positions"].reshape(-1, 87), state["cord"])
        t = np.arange(len(z["frame"]))/30
        save(out, "03_gantry", time_s=t, pose_time_s=t, nodes_m=z["positions"],
             velocity_mps=z["velocity"], motor_target_m=z["motor_target"],
             endpoint_force_N=z["endpoint_force_N"], segment_strain=z["segment_strain"],
             sag_mm=z["frame"][:, 1], peak_strain_pct=z["frame"][:, 2])

    latch = raw("latch.npy")
    connector = read(root / "connector.json")
    index = np.clip(np.arange(155)-12, 0, 118)*30
    np.testing.assert_array_equal(latch[index, 1:3], connector["ffc"])
    np.testing.assert_array_equal(latch[index, 3:5], connector["sides_mm"])
    save(out, "08_connector", pose_time_s=latch[::30, 0],
         **columns(latch, "time_s depth_mm latch_deg left_mm right_mm yaw_rad pull_N locked left_y_mm right_y_mm"))


def verify(folder):
    expected = [list(map(str, row)) for row in timeline()]
    with (folder / "timeline.csv").open(newline="") as f:
        if list(csv.reader(f)) != [HEADER] + expected:
            raise ValueError("Unexpected frame mapping")
    runs = {r[3] for r in expected}
    for name in sorted(runs):
        rows = [r for r in expected if r[3] == name]
        n = int(rows[0][2])
        with np.load(folder / (name + ".npz"), allow_pickle=False) as f:
            d = {key: f[key] for key in f.files}
        for j, key in [(4, "pose_time_s"), (5, "time_s")]:
            idx = np.array([int(row[j]) for row in rows])
            np.testing.assert_allclose(d[key][idx], [float(row[6]) for row in rows], atol=1e-8, rtol=0)
            extra = 7 if n == 2 and j == 5 else 0
            if len(d[key]) != idx.max() + 1 + extra:
                raise ValueError(name)
            rates = {1: 1440, 2: 240, 3: 30, 8: 1200, 9: 1440}
            hz = (40 if 5 <= n <= 8 else 30) if j == 4 else rates.get(n, 120)
            np.testing.assert_allclose(np.diff(d[key]), 1/hz, atol=1e-8, rtol=0)
        for key, v in d.items():
            if (v.dtype.kind not in "biuf" or not np.isfinite(v).all() or
                    len(v) not in (len(d["time_s"]), len(d["pose_time_s"]))):
                raise ValueError(f"{name}/{key}")
        if n in (1, 9):
            np.testing.assert_allclose(np.linalg.norm(d["body_xyz_xyzw"][:, 3:], axis=-1), 1, atol=2e-6)
            np.testing.assert_array_equal(d["closed"][-1], True)
            if n == 1:
                both = (d["normal_minus_N"] > 0) & (d["normal_plus_N"] > 0)
                np.testing.assert_array_equal(both, d["held"])
                np.testing.assert_array_equal(np.count_nonzero(np.diff(both)), 2)
        if n == 2:
            np.testing.assert_allclose(sum(d[k] for k in ("cup_mL", "airborne_mL", "bottle_mL", "spill_mL")), 345, atol=1e-9, rtol=0)
        if 4 <= n <= 7:
            np.testing.assert_allclose(np.linalg.norm(d["link_xyz_xyzw"][..., 3:], axis=-1), 1, atol=1e-9)
            if n == 4:
                np.testing.assert_allclose(d["nodes_m"][:, [0, -1]], d["command_m"][::4])
                np.testing.assert_equal(d["valid_guides"][-1], 3)
            if n == 6:
                np.testing.assert_array_equal(d["seated_nodes"][-60:], 48)
            if n == 7:
                np.testing.assert_allclose(1000*(.098-d["nodes_m"][:, 0, 0]), d["stop_gap_mm"][::3])
    print(f"Checked {len(runs)} runs, {len(expected)} frame/run pairs and {CUTS[-1]} video frames.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", type=Path, default=CASE)
    parser.add_argument("--build", type=Path, help="New output directory for a completed physics run")
    args = parser.parse_args()
    if args.build:
        args.build.mkdir(parents=True, exist_ok=False)
        soft(args.case, args.build)
        assembly(args.case, args.build)
        with (args.build / "timeline.csv").open("w", newline="", encoding="utf8") as fp:
            w = csv.writer(fp, lineterminator="\n")
            w.writerow(HEADER)
            w.writerows(timeline())
    verify(args.build or HERE)
