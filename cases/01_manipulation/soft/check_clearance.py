"""Run the rendered geometry checks in Node without a display, video or GPU.

Usage: python3 check_clearance.py
Set ESBUILD or NODE to override the executables on PATH.
"""

from pathlib import Path
import os
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent


def instrument(source):
    # Expose objects in the in-memory test bundle only. Fail on scene layout changes.
    probes = [
        ("    const handle=grid(face", "    const firstPiece=face.children.length"),
        ("    for(let d of [-1,1]){\n      const corner",
         "    ;(globalThis.handleParts??=[]).push(face.children.slice(firstPiece))"),
        ("  return {camera:[-.456,.602,.559]",
         "  globalThis.testMeshes={tip,pull,bottle,spread,teeth,teethHead,baseTooth,sides,slider}"),
    ]
    for marker, probe in probes:
        if source.count(marker) != 1:
            raise RuntimeError(f"Update the travel scene probe for {marker!r}")
        source = source.replace(marker, probe + "\n" + marker)
    return source


def main():
    bundled = HERE.parents[2] / "node_modules" / ".bin" / "esbuild"
    esbuild = os.environ.get("ESBUILD") or (str(bundled) if bundled.is_file() else "esbuild")
    source = instrument((HERE / "geometry.js").read_text(encoding="utf-8"))
    tests = (HERE / "clearance.js").read_text(encoding="utf-8")
    with tempfile.TemporaryDirectory() as folder:
        bundle = Path(folder) / "clearance.cjs"
        subprocess.run([esbuild, "--loader=js", "--platform=node", "--bundle",
                        "--log-level=error", f"--outfile={bundle}"], cwd=HERE,
                       check=True, text=True, input=source + "\n" + tests)
        subprocess.run([os.environ.get("NODE", "node"), str(bundle)], check=True, cwd=HERE)


if __name__ == "__main__":
    main()
