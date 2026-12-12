"""Check the released sidecars and derive the two CSV tables using only NumPy."""
import argparse
import csv
import io
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
CASE = HERE.parents[1] / 'cases' / '03_cable'


def chart_xyz(points):
    """Map row vectors from the solver to the plot axes, as in charts.py."""
    rotation = np.array([[-.565, 0, .825], [0, 1, 0], [-.825, 0, -.565]])
    rotation[:, [0, 2]] /= np.hypot(.565, .825)
    return (points - [195, -60, -95]) @ rotation + [-290, 0, 88]


def tables(sidecars):
    with np.load(CASE / 'dynamics' / 'reference.npz', allow_pickle=False) as data:
        cuts, ref = data['cuts'], data['ref']
    sim = np.loadtxt(CASE / 'dynamics' / 'raw.txt').reshape(ref.shape) * 1000
    with np.load(sidecars / 'continuous_control.npz', allow_pickle=False) as data:
        arm = dict(data)
    np.testing.assert_equal(cuts, [0, 304, 556, 754, 1037, 1281, 1449, 1650])
    np.testing.assert_equal(arm['cuts'], cuts)
    np.testing.assert_equal(arm['frame'], np.arange(len(ref)))
    np.testing.assert_equal(arm['seconds'], np.arange(len(ref)) / 25)
    np.testing.assert_equal(arm['control'].shape, (1650, 5))
    for name, values in arm.items():
        if values.dtype.kind != 'U' and not np.isfinite(values).all():
            raise ValueError(f'Invalid arm data in {name}')
    np.testing.assert_allclose(arm['tcp_mm'], ref[:, 0], atol=1e-6, rtol=0)
    np.testing.assert_allclose(arm['base_mm'], ref[:, -1], atol=1e-6, rtol=0)
    np.testing.assert_allclose(sim[:, [0, -1]], ref[:, [0, -1]], atol=1e-4, rtol=0)
    q = arm['control']
    np.testing.assert_allclose(q[:, 3] - q[:, 0], arm['elbow_bend'])
    for j, side in enumerate(('left', 'right')):
        xyz = arm[side + '_scene']
        uv = xyz[:, :, :2] / (1 + xyz[:, :, 2:] / arm['camera'][j, 6])
        uv += [328 + 624 * j, 253.5]
        np.testing.assert_allclose(uv, arm[side + '_uv'], atol=.001, rtol=0)
        np.testing.assert_allclose(uv[:, 1], arm['grip'][:, j], atol=.001, rtol=0)

    ref, sim = chart_xyz(ref), chart_xyz(sim)
    delta = sim[:, 1:9] - ref[:, 1:9]
    rms = np.sqrt(np.mean(np.sum(delta ** 2, axis=2), axis=1))
    trace = np.loadtxt(sidecars / 'trace.csv', delimiter=',', skiprows=1)
    stats = json.loads((sidecars / 'statistics.json').read_text())
    np.testing.assert_equal(len(stats), 7)
    np.testing.assert_allclose(trace[:, 3:7], np.c_[delta.mean(1), rms], atol=5.01e-6, rtol=0)
    arm_csv, markers_csv = io.StringIO(), io.StringIO()
    arms = csv.writer(arm_csv, lineterminator='\n')
    markers = csv.writer(markers_csv, lineterminator='\n')
    time = ['frame', 'segment', 'relative_s']
    arms.writerow(time + [name + '_rad' for name in arm['control_labels']] +
                  ['tool_angle_rad', 'elbow_bend_rad'] +
                  [f'{p}_{x}_mm' for p in ('tcp', 'clamp') for x in 'xyz'])
    markers.writerow(time + ['marker'] +
                     [f'{p}_{x}_mm' for p in ('sim', 'ref') for x in 'xyz'])
    tcp, clamp = chart_xyz(arm['tcp_mm']), chart_xyz(arm['base_mm'])
    for segment, (start, stop) in enumerate(zip(cuts, cuts[1:]), 1):
        ids = np.arange(start, stop)
        np.testing.assert_equal(trace[ids, :3], np.c_[ids, np.full_like(ids, segment), (ids-start)/25])
        np.testing.assert_equal(trace[ids, 7], (ids != start).astype(int))
        row = stats[segment-1]
        np.testing.assert_equal([row['segment'], row['from_frame'], row['until_exclusive']],
                                [segment, start, stop])
        values = rms[start+1:stop]
        np.testing.assert_allclose([row['rmse_mm'], row['max_frame_rmse_mm']],
                                   [np.sqrt(np.mean(values**2)), values.max()], atol=1e-9, rtol=0)
        for i in ids:
            key = [i, segment, f'{(i-start)/25:.2f}']
            angles = [*q[i], arm['angles'][i], arm['elbow_bend'][i]]
            arms.writerow(key + [f'{v:.10f}' for v in angles] +
                          [f'{v:.8f}' for v in (*tcp[i], *clamp[i])])
            for m in range(10):
                markers.writerow(key + [m+1] + [f'{v:.8f}' for v in (*sim[i, m], *ref[i, m])])
    print(f'7 takes, {len(ref)} frames, all-frame 3D RMS {np.sqrt(np.mean(rms**2)):.4f} mm')
    return {'arm.csv': arm_csv.getvalue(), 'markers.csv': markers_csv.getvalue()}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sidecars', type=Path, default=HERE,
                        help='Folder with continuous_control.npz, trace.csv and statistics.json')
    parser.add_argument('--out', type=Path, help='Write CSV files here instead of comparing them')
    args = parser.parse_args()
    for name, content in tables(args.sidecars).items():
        if args.out:
            args.out.mkdir(parents=True, exist_ok=True)
            (args.out / name).write_bytes(content.encode('ascii'))
        else:
            expected = np.loadtxt(io.StringIO(content), delimiter=',', skiprows=1)
            with (HERE / name).open(encoding='ascii') as source:
                np.testing.assert_equal(source.readline().strip(), content.split('\n', 1)[0])
                actual = np.loadtxt(source, delimiter=',')
            np.testing.assert_allclose(actual, expected, atol=1.01e-8, rtol=0)
            print(f'Checked {len(actual)} rows in {name}')
