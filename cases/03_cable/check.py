"""Audit the numerical replay, control inputs, plotted series and optional full film."""
from pathlib import Path
from hashlib import sha256
from tempfile import TemporaryDirectory
import argparse
import json
import cv2
import numpy as np

from cameras import sim, ref, cuts, track, here, solver, project
from dynamics.controls import get_input, command, settings, write
import charts


def inputs():
    length, boundary = get_input()
    assert boundary.shape == (1650, 13)
    assert np.array_equal(cuts[:-1], np.flatnonzero(boundary[:, 0]))
    assert np.array_equal(track[:, :30].reshape(-1, 10, 3), ref)
    assert np.isfinite(sim).all() and sim.shape == ref.shape == (1650, 10, 3)
    frames = (solver/'raw.txt').read_bytes().splitlines(keepends=True)
    records = json.loads((solver/'runs.json').read_text())
    params = json.loads((solver/'parameters.json').read_text())
    assert len(records) == len(params['takes']) == len(cuts)-1 == 7
    assert params['substeps'] == 20
    with TemporaryDirectory() as folder:
        path = Path(folder)/'drive.txt'
        for i, record in enumerate(records):
            a, b = cuts[i:i+2]
            assert record['take'] == i+1 and record['frames'] == b-a
            assert sha256(b''.join(frames[a:b])).hexdigest() == record['raw_sha256']
            take = params['takes'][i]
            assert len(take) == len(settings()) == 106
            p = np.array([take[name] for name, *_ in settings()])
            lengths, drives, args = command(length, boundary[a:b], p, params['substeps'])
            assert np.array_equal(drives[:, :7], boundary[a:b, :7])
            assert np.max(abs(drives[:, 13:])) <= .010
            assert np.allclose(np.float64(args), np.float64(record['args']), atol=1e-14, rtol=1e-14)
            write(path, lengths, drives)
            assert sha256(path.read_bytes()).hexdigest() == record['input_sha256'], (
                'Drive serialization differs for take %d. Check the NumPy version and CPU.' % (i+1))
    print('Verified seven trajectories and their terminal commands.')


def curves():
    d = sim[:, 1:-1] - ref[:, 1:-1]
    rotation = np.array([[-.565, 0, .825], [0, 1., 0], [-.825, 0, -.565]])
    rotation[:, [0, 2]] /= np.hypot(.565, .825)
    calculated = np.c_[d.mean(1) @ rotation, np.sqrt((d*d).sum(2).mean(1))]
    np.testing.assert_allclose(calculated, np.c_[charts.delta, charts.rms], atol=1e-9)
    assert np.array_equal(charts.raised, sim[:, 0, 1] > 210)
    print('Verified 6,600 readings. All-frame 3D RMS %.4f mm.' % np.sqrt(np.mean(calculated[:, 3]**2)))
    return calculated


def film(path, calculated):
    import arm_control as arm
    camera, grips, depths, angles, q = arm.solve()
    trace = np.loadtxt(here/'trace.csv', delimiter=',', skiprows=1)
    assert np.max(abs(trace[:, 3:7]-calculated)) < 6e-6
    with np.load(here/'continuous_control.npz') as motion:
        np.testing.assert_allclose(q, motion['control'], atol=1.e-7)
        for j, side in enumerate(('left', 'right')):
            uv = motion[side+'_uv']
            xyz = motion[side+'_scene']
            tip = project((sim, ref)[j][:, 0], camera[j], j)[:, :2]
            assert np.max(abs(uv[:, 0]-tip)) < .001
            assert np.max(abs(uv[:, 1]-grips[j])) < .001
            if j:
                assert np.max(abs(xyz[:, 1]-xyz[:, 2])) < .001
                fk = arm.fk(q, grips[j], depths[j], camera[j])
                assert np.max(abs(fk-uv[:, 3:7].reshape(1650, -1))) < .001
    stream = cv2.VideoCapture(str(path))
    assert stream.isOpened() and stream.get(cv2.CAP_PROP_FPS) == 25
    for i in range(1650):
        success, frame = stream.read()
        assert success and frame.shape == (720, 1280, 3), i
        assert frame[:60, 1080:].max() <= 2, i
    assert not stream.read()[0]
    stream.release()
    print('Verified all rendered frame dimensions, blank title margin, trace and arm geometry.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--video', type=Path, help='check the full render with its generated sidecars')
    opts = parser.parse_args()
    if not __debug__:
        raise SystemExit('Run without -O to enable assertions.')
    inputs()
    readings = curves()
    if opts.video:
        film(opts.video, readings)
