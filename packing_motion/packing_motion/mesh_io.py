"""STL 읽기·쓰기 (numpy만 사용). 메시 = (vertices (N, 3) float, faces (M, 3) int)."""

import struct

import numpy as np


def read_stl(path):
    """binary 또는 ASCII STL → (vertices, faces). 같은 위치의 꼭짓점은 합칩니다."""
    with open(path, "rb") as f:
        data = f.read()
    count = struct.unpack("<I", data[80:84])[0] if len(data) >= 84 else 0
    if len(data) == 84 + 50 * count:  # binary
        rec = np.frombuffer(data[84:], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]),
                            count=count)
        tri = rec["v"].astype(float)
    else:  # ASCII
        tri = np.array([[float(x) for x in line.split()[1:4]] for line in data.decode(errors="ignore").splitlines()
                        if line.strip().startswith("vertex")]).reshape(-1, 3, 3)
    flat = tri.reshape(-1, 3)
    vertices, inverse = np.unique(np.round(flat, 9), axis=0, return_inverse=True)
    return vertices, inverse.reshape(-1, 3)


def write_stl(path, vertices, faces, header=b"packing_motion"):
    """binary STL로 저장합니다."""
    v = np.asarray(vertices, float)[np.asarray(faces, int)]
    normals = np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0])
    length = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.divide(normals, length, out=np.zeros_like(normals), where=length > 0)
    rec = np.zeros(len(v), dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    rec["n"], rec["v"] = normals, v
    with open(path, "wb") as f:
        f.write(header[:80].ljust(80, b"\0"))
        f.write(struct.pack("<I", len(v)))
        f.write(rec.tobytes())


def transform_mesh(mesh, matrix):
    vertices, faces = mesh
    return (np.asarray(vertices) @ matrix[:3, :3].T + matrix[:3, 3]), faces
