"""Exercise CPU dynamics, inspect all bundled inputs and check the GPU commands."""
import json
from pathlib import Path
import sys
import numpy as np

ROOT = Path(__file__).resolve().parent
SOFT = ROOT / 'soft'
sys.path[:0] = [str(SOFT), str(ROOT / 'assembly')]
import connector
import mechanics
import prepare
import zippers
from loads.prepare import controls
from loads.launch import command
from pour.full import drive


def read(name):
    return json.loads((SOFT / name).read_text())


def check():
    assert __debug__, "Run without -O so the numerical checks are enabled"
    assert all(np.isfinite(a).all() for a in mechanics.SOURCE.values())
    locked, states = read('lock.json'), read('zippers.json')
    servo = np.asarray([row.split() for row in controls()], dtype=float)
    assert servo.shape == (801, 7)
    payloads = read('loads/tracks.json')
    grip = np.asarray(payloads['vialGrip'])
    assert grip.shape == (523, 5) and np.isfinite(grip).all()
    vial = np.asarray(payloads['bag'])
    np.testing.assert_allclose(vial[:196, :3], np.tile([-.157, .0065, -.2098], (196, 1)), atol=.0001)
    assert np.flatnonzero(vial[:, 1] > .0066)[0] == 197
    contact = np.minimum(grip[:, 1], grip[:, 2])
    np.testing.assert_array_equal(np.flatnonzero(contact > 0), np.arange(195, 275))
    assert grip[195:275, 4].max() < .001
    assert np.all(grip[:, 3] <= 1.44 * contact + 1.e-5)
    commands = command(servo, 1.04, 274.61)
    for n, key, count in [(1, 'bag', 523), (9, 'zip', 278)]:
        jaw = commands[commands[:, 0] == n, 2:6]
        np.testing.assert_allclose(jaw, payloads[key+'Jaw'], rtol=0, atol=5.1e-10)
        poses = np.asarray(payloads[key])
        assert poses.shape == (count, 7) and np.isfinite(poses).all()
        np.testing.assert_allclose(np.linalg.norm(poses[:, 3:], axis=1), 1, atol=2e-6)
        opts = dict(placement=zippers.TARGET_X, drop_time=9.074, bounce=.255) if n == 1 else {}
        mechanics.driver = zippers.calibrated
        try:
            result, a = mechanics.zip_case(n, mechanics.DEFAULT[n][1], 1, **opts)
        finally:
            mechanics.driver = zippers.original_driver
        assert result['ok'] and a['closed'][count - 1].all()
        np.testing.assert_array_equal(a['closed'][:count], locked[key])
        np.testing.assert_allclose(a['rails'][:count, 0, :, 2], np.asarray(states[key])[:, 5:], atol=1e-9)
    rod = mechanics.gantry(1.07, 1)[1]['positions'].reshape(216, -1)
    np.testing.assert_allclose(rod, read('state.json')['cord'], atol=1e-7)
    latch = connector.ribbon(1200, np.asarray(read('switch.json')))
    sample = latch[np.clip(np.arange(155)-12, 0, 118)*30]
    np.testing.assert_allclose(sample[:, 1:3], read('connector.json')['ffc'], atol=1e-7)
    drive_data = drive(**read('pour/u1.json'))
    assert drive_data.shape == (877 * 20, 5) and np.isfinite(drive_data).all()
    volume = np.asarray(read('volume.json'))
    assert volume.shape == (877, 9) and np.isfinite(volume).all()
    np.testing.assert_allclose(volume[:, [0, 6, 7, 8]].sum(1), 345, rtol=0, atol=1e-9)
    print('Jaw commands, locks, rod, latch, bottle controller and saved fluid balance passed.')
    solves = prepare.drivers.solves()
    assert set(solves) == set(prepare.source) == {'40','50','51','60','70','71'}
    for key, (positions, stats) in solves.items():
        assert np.isfinite(positions).all() and np.isfinite(stats).all()
        np.testing.assert_allclose(stats[:, 8], np.arange(len(stats))/120, atol=1e-10)
    assert solves['40'][1][-1, 0] == 3
    assert np.all(solves['60'][1][-60:, 5] == 48)
    assert all(solves[k][1][-1, 7] == 2 for k in ['70', '71'])
    print('Six workcell solves passed. GPU particle and payload integrations require the physics stage.')


if __name__ == '__main__':
    check()
