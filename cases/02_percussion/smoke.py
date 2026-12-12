"""Compile the concert engine and integrate the first strike from rest."""
import json
import tempfile
from pathlib import Path
import numpy as np
from perform import prepare, run, traces, here, sim, RATE
from hat_pattern import targets

def main():
    settings = json.loads((here / 'selected.json').read_text())
    with tempfile.TemporaryDirectory(dir=here) as folder:
        work = Path(folder)
        prepare(work)
        controls = np.fromfile(work / 'concert.bin', dtype='f8').reshape(14000, 68)
        assert np.isfinite(controls).all()
        with np.load(sim.SOURCE / 'concert.npz', allow_pickle=False) as data:
            _, goals, score = targets(controls, sim.SCORE, data['hits'])
        assert len(goals) == len(score) == 26
        assert sum(e['L'] == 'hat' for e in score) == 11
        assert sum(bool(e[h]) for e in score for h in sim.HANDS) == 59
        run(work, settings['parameters'], pilot=True)
        readings = traces(work)
        assert all(np.isfinite(x).all() for x in readings.values())
        force = readings['forceN']
        assert 17.5 < force.max() < 19.5 and .39 < force.sum()/RATE < .45
        assert np.ptp(readings['micPa']) > 0 and np.ptp(readings['modalM']) > 0
        print('OK. Generated 59 targets including 11 hi-hat strokes.')
        print('First snare contact at 192 kHz, integrated from rest through 2.971 s')
        print(f"Peak {force.max():.3f} N, impulse {force.sum()/RATE:.6f} N s.")

if __name__ == '__main__':
    main()
