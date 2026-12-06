"""Prepare the pinned Berlin factory photogrammetry scan for Gazebo Harmonic."""
import hashlib
import json
from pathlib import Path
import struct
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
ASSETS = ROOT / "external/factory-scan"
SHA256 = "a77befb97671f791a71dcea1f004f17cc6fd2795e9a1a440ba0bbe1ef04ebf09"
SOURCE = "https://huggingface.co/datasets/allenai/objaverse/resolve/main/glbs/000-000/b7866279b7224c48a31b85fe7cedae59.glb"


def read_scan():
    raw = (ASSETS / "berlin.glb").read_bytes()
    if hashlib.sha256(raw).hexdigest() != SHA256:
        raise ValueError("Berlin scan checksum mismatch")
    length = struct.unpack_from("<I", raw, 12)[0]
    doc = json.loads(raw[20:20+length])
    blob = memoryview(raw)[28+length:]

    def values(index):
        a = doc["accessors"][index]
        view = doc["bufferViews"][a["bufferView"]]
        cols = {"SCALAR": 1, "VEC2": 2, "VEC3": 3}[a["type"]]
        dtype = {5125: "<u4", 5126: "<f4"}[a["componentType"]]
        return np.ndarray((a["count"], cols), dtype, buffer=blob,
                          offset=view.get("byteOffset", 0)+a.get("byteOffset", 0),
                          strides=(view.get("byteStride", 4*cols), 4))

    # The two textured primitives share an identity world transform in glTF.
    # The separate untextured mesh is outside the photographic reconstruction.
    meshes = []
    for mesh in doc["meshes"]:
        for prim in mesh["primitives"]:
            att = prim["attributes"]
            if "TEXCOORD_0" not in att:
                continue
            v = values(att["POSITION"])
            xyz = np.column_stack((v[:,0], -v[:,2], v[:,1]))
            uv = values(att["TEXCOORD_0"]).copy()
            uv[:,1] = 1 - uv[:,1]
            n = values(att["NORMAL"])
            normals = np.column_stack((n[:,0], -n[:,2], n[:,1]))
            meshes.append((xyz, uv, normals, values(prim["indices"]).reshape(-1,3)))
    view = doc["bufferViews"][doc["images"][0]["bufferView"]]
    start = view["byteOffset"]
    return meshes, blob[start:start+view["byteLength"]]


def prepare():
    obj = ASSETS / "factory-hall.obj"
    if not (ASSETS / "berlin.glb").is_file():
        raise SystemExit("Download the factory scan with bash scripts/setup_factory_scan.sh")
    meshes, texture = read_scan()
    if obj.is_file() and all((ASSETS / f).is_file() for f in ("factory.jpg", "factory.mtl")):
        return obj
    (ASSETS / "factory.jpg").write_bytes(texture)
    (ASSETS / "factory.mtl").write_text("newmtl photo\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nmap_Kd factory.jpg\n")
    temp = obj.with_suffix(".tmp")
    with temp.open("w") as out:
        out.write("mtllib factory.mtl\nusemtl photo\n")
        offset = 1
        for xyz, uv, normals, triangles in meshes:
            np.savetxt(out, xyz, fmt="v %.6f %.6f %.6f")
            np.savetxt(out, uv, fmt="vt %.7f %.7f")
            np.savetxt(out, normals, fmt="vn %.7f %.7f %.7f")
            faces = np.repeat(triangles + offset, 3, axis=1)
            np.savetxt(out, faces, fmt="f %d/%d/%d %d/%d/%d %d/%d/%d")
            offset += len(xyz)
    temp.replace(obj)
    return obj


if __name__ == "__main__":
    print(prepare())
