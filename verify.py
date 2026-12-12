"""Verify the source archive and optionally the three distributed MP4s."""
from argparse import ArgumentParser
from hashlib import sha256
from pathlib import Path

ROOT = Path(__file__).resolve().parent

def check(index, folder):
    lines = (ROOT / index).read_text(encoding="utf-8").splitlines()
    if not lines:
        raise ValueError("Empty manifest")
    for line in lines:
        expected, relative = line.split("  ", 1)
        path = (folder / relative).resolve()
        if not path.is_relative_to(folder.resolve()):
            raise ValueError(relative)
        value = sha256()
        with path.open("rb") as data:
            for chunk in iter(lambda: data.read(1024 * 1024), b""):
                value.update(chunk)
        if value.hexdigest() != expected:
            raise ValueError(f"Checksum mismatch for {relative}")
    print(f"Verified {len(lines)} files against {index}.")

if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--videos", type=Path)
    args = parser.parse_args()
    check("source.sha256", ROOT)
    if args.videos:
        check("videos.sha256", args.videos)
