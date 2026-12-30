"""Compare regenerated quadruped print parts with the released STL exports."""

from pathlib import Path
import struct

import numpy as np


TRIANGLE = np.dtype([
    ("normal", "<f4", (3,)),
    ("vertices", "<f4", (3, 3)),
    ("attributes", "<u2"),
])
PART_COUNT = 37
BOUNDS_TOLERANCE_MM = 0.001
VOLUME_TOLERANCE_MM3 = 0.01


def mesh_properties(path):
    with path.open("rb") as file:
        header = file.read(84)
        if len(header) != 84:
            raise ValueError(f"{path.name}: incomplete STL header")
        triangle_count = struct.unpack_from("<I", header, 80)[0]
        if path.stat().st_size != 84 + triangle_count * TRIANGLE.itemsize:
            raise ValueError(f"{path.name}: STL size does not match its header")
        triangles = np.fromfile(file, dtype=TRIANGLE)["vertices"].astype(np.float64)

    if not len(triangles) or not np.isfinite(triangles).all():
        raise ValueError(f"{path.name}: STL needs finite vertex coordinates")

    vertices = triangles.reshape(-1, 3)
    bounds = np.stack((vertices.min(axis=0), vertices.max(axis=0)))
    signed_volume = np.einsum(
        "ij,ij->",
        triangles[:, 0],
        np.cross(triangles[:, 1], triangles[:, 2]),
    ) / 6
    return bounds, abs(signed_volume)


def main():
    cad = Path(__file__).resolve().parent
    released = {stl.name: stl for stl in (cad / "print-parts").glob("*.stl")}
    generated = {
        stl.name: stl for stl in (cad / "Regenerated" / "Print_parts").glob("*.stl")
    }
    if len(released) != PART_COUNT or released.keys() != generated.keys():
        raise SystemExit(
            f"Expected {PART_COUNT} matching filenames. "
            f"Missing: {sorted(released.keys() - generated.keys())}. "
            f"Unexpected: {sorted(generated.keys() - released.keys())}."
        )

    for name in sorted(released):
        old_bounds, old_volume = mesh_properties(released[name])
        new_bounds, new_volume = mesh_properties(generated[name])
        if not np.allclose(old_bounds, new_bounds, atol=BOUNDS_TOLERANCE_MM, rtol=0):
            raise SystemExit(f"{name}: coordinate bounds differ")
        if abs(old_volume - new_volume) > VOLUME_TOLERANCE_MM3:
            raise SystemExit(f"{name}: enclosed volume differs")

    print(f"Verified coordinate bounds and enclosed volume for all {PART_COUNT} STLs.")


if __name__ == "__main__":
    main()
