"""Decode each segment and the joined export without relying on frame-count tags."""
from pathlib import Path
import sys
import cv2


def inspect(path, expected):
    video = cv2.VideoCapture(str(path))
    try:
        assert video.isOpened(), path
        assert abs(video.get(cv2.CAP_PROP_FPS) - 30) < .001
        n = 0
        while True:
            ok, img = video.read()
            if not ok:
                break
            assert img.shape == (720, 1280, 3)
            n += 1
        assert n == expected, (path, n, expected)
        print(path.name, n, 'frames, 1280 x 720, 30 fps')
    finally:
        video.release()


if __name__ == '__main__':
    folder = Path(sys.argv[1])
    for name, count in [('early',1616),('workcell',757),('late',433),('01_manipulation',2806)]:
        inspect(folder / (name+'.mp4'), count)
