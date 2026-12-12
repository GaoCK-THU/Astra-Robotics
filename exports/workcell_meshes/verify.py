"""Check the workcell GLB subset with Python + NumPy, independently of the exporter."""
import argparse
import json
from pathlib import Path
import struct

import numpy as np

HERE = Path(__file__).resolve().parent
REQUIRED = {
    'bag_only_510': 'Zipper slider', 'travel_bag_235': 'Vial', 'zipper_418': 'Slider gripper',
    'vial_only_195': 'Vial', 'connector_2436': 'Latch', 'zip_seal_2675': 'Threaded nut',
    'bottle_612': 'PET bottle and printed wrap', 'pour_976': 'PET bottle and printed wrap',
    'bottle_only_1370': 'PET bottle and printed wrap', 'gantry_1518': 'Service loop',
    'cloth_a_1980': 'Draped cloth', 'cloth_b_1980': 'Draped cloth',
    'hose_a_2322': 'Hose', 'hose_b_2322': 'Hose', 'routing_1825': 'Routed cable',
    'ring_2120': 'O-ring',
}


def verify(path, label):
    def check(condition):
        if not condition:
            raise ValueError(f"Invalid GLB structure or geometry in {path.name}")

    b = path.read_bytes()
    magic, version, length, size, chunk = struct.unpack_from("<4sIII4s", b)
    check((magic, version, length, chunk) == (b"glTF", 2, len(b), b"JSON"))
    doc = json.loads(b[20:20+size])
    length, chunk = struct.unpack_from("<I4s", b, 20+size)
    start = 28+size
    check(chunk == b"BIN\0" and length == len(b)-start and doc["buffers"] == [{"byteLength": length}])
    check("images" not in doc and "extensionsUsed" not in doc)
    scene = doc["scenes"][0]
    check(scene["extras"] == {"frame": int(path.stem.split("_")[-1]), "fps": 30})
    nodes = doc["nodes"]
    visited = set()
    queue = scene["nodes"].copy()
    while queue:
        i = queue.pop()
        check(i not in visited and 0 <= i < len(nodes))
        visited.add(i)
        node = nodes[i]
        queue.extend(node.get("children", []))
        if "matrix" in node:
            m = np.array(node["matrix"]).reshape(4, 4).T
            check(np.isfinite(m).all() and abs(np.linalg.det(m)) > 1e-18)
        if "mesh" in node:
            check(0 <= node["mesh"] < len(doc["meshes"]))
    check(len(visited) == len(nodes) and any(n["name"] == label for n in nodes))
    arrays = []
    for a in doc["accessors"]:
        view = doc["bufferViews"][a["bufferView"]]
        offset, size = view["byteOffset"], view["byteLength"]
        check(offset % 4 == 0 and 0 <= offset < offset+size <= length)
        dtype = {5126: "<f4", 5125: "<u4", 5123: "<u2"}[a["componentType"]]
        data = np.frombuffer(b, dtype=dtype, count=size//np.dtype(dtype).itemsize, offset=start+offset)
        data = data.reshape(a["count"], {"VEC3": 3, "SCALAR": 1}[a["type"]])
        check(np.isfinite(data).all())
        if "min" in a:
            np.testing.assert_array_equal(data.min(0), a["min"])
            np.testing.assert_array_equal(data.max(0), a["max"])
        arrays.append(data)
    for mesh in doc["meshes"]:
        for prim in mesh["primitives"]:
            attrs = prim["attributes"]
            p, n = arrays[attrs["POSITION"]], arrays[attrs["NORMAL"]]
            idx = arrays[prim["indices"]]
            check(p.shape == n.shape and idx.size % 3 == 0 and idx.max() < len(p))
            check(0 <= prim["material"] < len(doc["materials"]))
            np.testing.assert_allclose(np.linalg.norm(n, axis=1), 1, atol=1e-5)
    if label.startswith("PET"):
        wall = next(n for n in nodes if n["name"] == label)
        check(len(doc["meshes"][wall["mesh"]]["primitives"]) == 2)
    if path.stem.startswith("zip_seal"):
        check(sum(n["name"] == "Interlock" for n in nodes) == 3)
    if label == "Draped cloth":
        cloth = next(n for n in nodes if n["name"] == label)
        primitive = doc["meshes"][cloth["mesh"]]["primitives"][0]
        with np.load(HERE.parent / "01_manipulation" / ("05_" + path.stem[:-5] + ".npz"),
                     allow_pickle=False) as run:
            pose = scene["extras"]["frame"] - 1862 - 12
            np.testing.assert_array_equal(arrays[primitive["attributes"]["POSITION"]],
                                          run["nodes_m"][pose].astype("f4"))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, nargs="?", default=HERE)
    folder = parser.parse_args().folder
    for name, label in REQUIRED.items():
        verify(folder / (name + ".glb"), label)
    print(f"Checked {len(REQUIRED)} GLB snapshots.")
