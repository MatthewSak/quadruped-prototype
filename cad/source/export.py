"""Export the original quadruped assemblies and individually oriented prototype parts."""

from pathlib import Path
import struct

import manifold3d as mf
import numpy as np

from legs import leg_parts
from electronics import electronics_parts, spacer_set
from camera import camera_parts
from print_chassis import split_chassis_parts
from print_hood import hood_print_parts, orient_hood_for_print


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "outputs/Original_robot_RevE"
FACET = np.dtype([("normal", "<f4", (3,)), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")])
DREAMER_VOLUME = (230, 150, 140)


def faces(solid):
    if solid.status() != mf.Error.NoError or solid.is_empty():
        raise ValueError(f"Invalid part geometry: {solid.status()}")
    mesh = solid.to_mesh()
    return np.asarray(mesh.vert_properties[mesh.tri_verts, :3])


def write_stl(path, parts):
    cells = np.concatenate([faces(solid) for _, solid, _ in parts])
    normals = np.cross(cells[:,1]-cells[:,0], cells[:,2]-cells[:,0])
    lengths = np.linalg.norm(normals, axis=1)
    if not np.all(lengths > 0):
        raise ValueError(f"Zero area facet in {path.name}")
    data = np.zeros(len(cells), dtype=FACET)
    data["normal"] = normals / lengths[:,None]
    data["vertices"] = cells
    with path.open("wb") as file:
        file.write(path.stem.encode("ascii").ljust(80,b"\0"))
        file.write(struct.pack("<I",len(data)))
        file.write(data.tobytes())


def printable_components(tucked=False):
    return (split_chassis_parts() + electronics_parts() + camera_parts()
            + hood_print_parts() + leg_parts(tucked))


def assembly(tucked=False):
    installed = printable_components(tucked) + spacer_set()
    ground = min(solid.bounding_box()[2] for _, solid, _ in installed)
    return [(name, solid.translate((0,0,-ground)), color) for name, solid, color in installed]


def print_layout(name, solid):
    if name.startswith("Vented_hood_"):
        solid = orient_hood_for_print(name, solid)
    elif name.endswith(("_thigh", "_shin")):
        solid = solid.rotate((90 if "_left_" in name else -90, 0, 0))
    elif name.endswith("_foot"):
        solid = solid.rotate((90, 0, 0))
    elif name.endswith("_offset_carrier"):
        solid = solid.rotate((0, 90, 0))
    x0, y0, z0, x1, y1, z1 = solid.bounding_box()
    for length, limit in zip((x1-x0, y1-y0, z1-z0), DREAMER_VOLUME):
        if length > limit-10:
            raise ValueError(f"{name} leaves less than 10 mm total build volume clearance")
    return solid.translate((-(x0+x1)/2, -(y0+y1)/2, -z0))


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    folder = OUT/"Dreamer_print_parts"
    folder.mkdir(exist_ok=True)
    expected = set()
    for tucked, pose in ((False,"standing"),(True,"tucked")):
        parts = assembly(tucked)
        write_stl(OUT/f"Original_robot_{pose}.stl", parts)
        print(pose, len(parts), "components and", sum(len(faces(s)) for _,s,_ in parts), "triangles", flush=True)
    for name, solid, color in printable_components():
        if name.endswith("_pin"):
            continue  # These show the metal joint axes in the assembled preview.
        expected.add(f"{name}.stl")
        write_stl(folder/f"{name}.stl", [(name, print_layout(name, solid), color)])
    for stale in folder.glob("*.stl"):
        if stale.name not in expected:
            stale.unlink()


if __name__ == "__main__":
    main()
