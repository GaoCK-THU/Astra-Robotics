"""Select assembly configurations using the video frame map."""
import csv
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent / "01_manipulation"
FRAMES = {4: 1825, 5: 1980, 6: 2120, 7: 2322}


def selected():
    with (ROOT / "timeline.csv").open(newline="") as file:
        for row in csv.DictReader(file):
            frame, scene = int(row["video_frame"]), int(row["scene"])
            if frame != FRAMES.get(scene):
                continue
            run = row["run"]
            pose, sample = int(row["pose_index"]), int(row["sample_index"])
            with np.load(ROOT / (run + ".npz"), allow_pickle=False) as d:
                # Only the jaw offset and ring mean height enter the geometry update.
                yield dict(scene=scene, frame=frame, name=run[3:],
                           position=d["nodes_m"][pose].tolist(),
                           tips=d["ik_target_m"][pose].tolist(),
                           seconds=float(d["time_s"][sample]),
                           offset=float(d["jaw_half_m"][sample]),
                           height=float(d["mean_y_m"][sample]) if scene == 6 else None)


if __name__ == "__main__":
    print(json.dumps(list(selected()), allow_nan=False))
