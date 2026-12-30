"""Export Rev E assembly meshes in millimetres for the exploded body view."""

import base64
import json
from pathlib import Path

import numpy as np

from camera import camera_parts, camera_proxy
from electronics import electronics_parts, hardware_proxies
from legs import leg_parts
from print_chassis import split_chassis_parts
from print_hood import hood_print_parts


OUTPUT = Path(__file__).with_suffix(".json")
UNITS_PER_MM = 40

# (short label, group, kind, material color, displacement XYZ in mm)
PARTS = {
    "Chassis_front": ("Front chassis half", "body", "cad", "#455860", (15, 0, 0)),
    "Chassis_rear": ("Rear chassis half", "body", "cad", "#455860", (-15, 0, 0)),
    "Chassis_splice_left": ("Left chassis splice", "body", "cad", "#83939b", (0, 13, 9)),
    "Chassis_splice_right": ("Right chassis splice", "body", "cad", "#83939b", (0, -13, 9)),
    "Vented_hood_front": ("Front hood", "hood", "cad", "#d3ddd6", (29, 48, 145)),
    "Vented_hood_rear": ("Rear hood", "hood", "cad", "#d3ddd6", (-40, 38, 130)),
    "Battery_sled": ("Battery cradle", "battery", "cad", "#477f9d", (0, -26, 21)),
    "Battery_envelope": ("Battery pack envelope", "battery", "envelope", "#b07543", (0, -30, 42)),
    "Pi_case_sled": ("Raspberry Pi tray", "pi", "cad", "#477f9d", (6, 36, 44)),
    "CanaKit_case_envelope": ("Pi 4B CanaKit case envelope", "pi", "envelope", "#578377", (6, 42, 67)),
    "Rear_power_shelf_lower": ("Lower rear shelf", "rear", "cad", "#477f9d", (-36, 0, 15)),
    "Lower_servo_UBEC": ("Lower servo regulator envelope", "rear", "envelope", "#b07543", (-36, 0, 23)),
    "Rear_power_shelf_upper": ("Upper rear shelf", "rear", "cad", "#477f9d", (-36, 0, 31)),
    "Upper_servo_UBEC": ("Upper servo regulator envelope", "rear", "envelope", "#b07543", (-36, 0, 39)),
    "Rear_logic_supply_shelf": ("Rear 5 V supply shelf", "rear", "cad", "#477f9d", (-36, 0, 47)),
    "Five_volt_regulator_envelope": ("5 V regulator envelope", "rear", "envelope", "#b07543", (-36, 0, 54)),
    "WAGO_5V_shelf": ("5 V / GND WAGO shelf", "rear", "cad", "#477f9d", (-36, 0, 57)),
    "WAGO_block_-12.5": ("WAGO GND connector", "rear", "envelope", "#a7b4b0", (-36, -5, 67)),
    "WAGO_block_12.5": ("WAGO +5 V connector", "rear", "envelope", "#a7b4b0", (-36, 5, 67)),
    "Front_control_shelf_lower": ("Lower front control shelf", "front", "cad", "#477f9d", (36, 0, 16)),
    "PCA9685_envelope": ("PCA9685 board envelope", "front", "envelope", "#57927a", (36, 0, 28)),
    "Front_control_shelf_upper": ("Upper front control shelf", "front", "cad", "#477f9d", (36, 0, 38)),
    "ESP32_envelope": ("ESP32 board envelope", "front", "envelope", "#57927a", (36, 0, 50)),
    "Camera_carrier": ("USB camera carrier", "camera", "cad", "#455860", (42, -5, 6)),
    "USB_camera_envelope": ("USB camera envelope", "camera", "envelope", "#46555d", (56, -5, 25)),
    "Lens": ("Camera lens envelope", "camera", "envelope", "#5aaac1", (56, -5, 25)),
}

LEG_NAMES = {
    "clevis": "roll bracket", "offset_carrier": "pitch bracket",
    "thigh": "thigh", "shin": "shin", "foot": "foot",
}
LEG_OFFSETS = {
    "clevis": (6, 11, -2), "offset_carrier": (9, 21, -5),
    "thigh": (11, 31, -9), "shin": (15, 37, -17), "foot": (19, 42, -23),
}
SPACERS = {
    "M3_rear_1_": ((-36, 0, 26), "Rear lower spacer set"),
    "M3_rear_2_": ((-36, 0, 41), "Rear middle spacer set"),
    "M3_rear_3_": ((-36, 0, 53), "Rear upper spacer set"),
    "M3_front_1_": ((36, 0, 29), "Front spacer set"),
}


def encode_array(array, dtype):
    return base64.b64encode(np.ascontiguousarray(array, dtype=dtype).tobytes()).decode("ascii")


def mesh_record(name, group, kind, color, offset, solids, *, smooth_angle=None):
    points = []
    faces = []
    normals = []
    vertex_start = 0
    for solid in solids:
        if smooth_angle is not None:
            solid = solid.calculate_normals(min_sharp_angle=smooth_angle)
        mesh = solid.to_mesh()
        points.append(mesh.vert_properties[:, :3])
        if smooth_angle is not None:
            normals.append(mesh.vert_properties[:, 3:6])
        faces.append(mesh.tri_verts + vertex_start)
        vertex_start += len(mesh.vert_properties)
    vertices = np.concatenate(points)
    indices = np.concatenate(faces)
    quantized = np.rint(vertices * UNITS_PER_MM)
    if np.max(np.abs(quantized)) > 32767 or vertex_start > 65536:
        raise ValueError(f"Mesh out of range for bank: {name}")
    center = np.round((np.min(vertices, axis=0) + np.max(vertices, axis=0)) * 0.5, 2)
    record = {"name": name, "group": group, "kind": kind, "color": color, "offset": offset,
              "p": [float(v) for v in center], "v": encode_array(quantized, "<i2"),
              "i": encode_array(indices, "<u2")}
    if normals:
        record["n"] = encode_array(np.rint(np.clip(np.concatenate(normals), -1, 1) * 127), "i1")
    return record


def export():
    solid_list = (split_chassis_parts() + hood_print_parts() + electronics_parts()
                  + hardware_proxies() + camera_parts() + camera_proxy() + leg_parts())
    solids = {name: (solid, color) for name, solid, color in solid_list}
    records = [mesh_record(*params, [solids[key][0]]) for key, params in PARTS.items()]

    for side, y in (("ground", -12.5), ("positive", 12.5)):
        levers = [solid for name, (solid, _) in solids.items() if name.startswith(f"Lever_{y}_")]
        direction = -5 if y < 0 else 5
        records.append(mesh_record(f"WAGO {side} levers", "rear", "envelope", "#ed8a47",
                                   (-36, direction, 67), levers))

    for prefix, (offset, name) in SPACERS.items():
        group = "rear" if prefix.startswith("M3_rear_") else "front"
        spacer_solids = [solid for key, (solid, _) in solids.items() if key.startswith(prefix)]
        records.append(mesh_record(name, group, "cad", "#a7b2b5", offset, spacer_solids))

    for key, solid, color in leg_parts():
        end, side, part = key.split("_", 2)
        if part not in LEG_NAMES:
            continue
        x, y, z = LEG_OFFSETS[part]
        offset = (x if end == "front" else -x, y if side == "left" else -y, z)
        name = f"{end.capitalize()} {side} {LEG_NAMES[part]}"
        records.append(mesh_record(name, "leg", "cad", color, offset, [solid]))

    OUTPUT.write_text(json.dumps(records, separators=(",", ":")))
    print(f"{len(records)} meshes, {OUTPUT.stat().st_size:,} bytes: {OUTPUT}")


if __name__ == "__main__":
    export()
