"""Pack the wider chassis and 12-joint assembly for the interactive view."""

import base64
import gzip
import json
import sys
from pathlib import Path

from body import box
from camera import camera_parts, camera_proxy
from compact_shoulder import shoulder_layout
from covered_roll import cover_hardware, covered_saddle
from exploded_dm996_data import add_drive, mul, servo_stack
from exploded_data import OUTPUT as BODY_DATA, PARTS, mesh_record
from flush_shoulder import side_panel
from integrated_legs import integrated_leg_layout
from legs import PIVOT_X
from long_chassis import DX, DY, extended_chassis_parts, extended_hood_parts


BASE = Path(__file__).resolve().parent
RAIL_OFFSET = (15, 0, 0)
LEG_OFFSET = (14, -29, -7)
THIGH_COLOR = "#d3ddd6"
SHIN_COLOR = "#394650"
STANDING_KNEE_ROTATION = 22
# Rear legs have the same standing pitch, so their geometry translates along X.
OTHER_CORNERS = (
    ("Front left", 0, -1),
    ("Rear right", -2 * (PIVOT_X + DX), 1),
    ("Rear left", -2 * (PIVOT_X + DX), -1),
)


def drive_records(chassis, panels):
    records = []
    shoulder = shoulder_layout()
    knee = integrated_leg_layout(thigh=shoulder["thigh"][1])
    pivot = knee["origin"]
    negative_pivot = tuple(-value for value in pivot)

    def stand(solid):
        return solid.translate(negative_pivot).rotate((0, STANDING_KNEE_ROTATION, 0)).translate(pivot)

    def locate(solid):
        return solid.translate((DX, -DY, 0))

    def add(part, scenes, offset=(0, 0, 0), *, full=None, label=None,
            overview_label=None, overview_offset=(0, 0, 0), note=None,
            smooth_angle=None, placed=False):
        if not placed:
            name, solid, color = part
            part = (name, locate(solid), color)
        add_drive(records, part, scenes, offset, label=label, note=note,
                  overview_label=overview_label,
                  overview_offset=overview_offset if "motors" in scenes else None,
                  smooth_angle=smooth_angle)
        if full is not None:
            records[-1]["fullOffset"] = full

    color = shoulder["chassis"][2]
    rail_clip = box(28+DX, -85-DY, -12, 98, 56, 66)
    add(("Front chassis corner", chassis ^ rail_clip, color), ["motors"], placed=True)
    rail_section = chassis ^ box(36+DX, -70-DY, -4, 84, 42, 56)
    add(("Chassis side rail", rail_section, color), ["roll"], (0, 21, 0),
        label="Chassis rail", note="The roll pocket bolts into the two side-rail holes.", placed=True)
    name, saddle, color = shoulder["roll_saddle"]
    add((name, covered_saddle(saddle), color), ["motors", "roll"], full=RAIL_OFFSET,
        label="Fixed roll mount", note="The DM996 sits along the chassis rail with its output pointing forward.")
    _, cover_nuts = cover_hardware()
    add(("Side panel captive nuts", cover_nuts, "#a7adb1"), ["motors", "roll"], full=RAIL_OFFSET,
        note="Captive nuts in the fixed roll mount hold the side panel screws.")
    for panel_name, solid, panel_color in panels:
        cut = solid ^ box(28+DX, -119, -20, 115, 74, 105)
        if cut.is_empty():
            continue
        screws = "screw" in panel_name.lower()
        label_name = "Front side panel screws" if screws else panel_name
        add((label_name, cut, panel_color), ["motors", "roll"],
            (0, -92 if screws else -65, -36),
            label=None if screws else "Side panel",
            overview_label=None if screws else "Roll servo behind side panel",
            overview_offset=(0, -56 if screws else -41, 0), placed=True)
    add(shoulder["rail_fasteners"], ["motors", "roll"], (0, 36, 0), full=RAIL_OFFSET,
        note="Two M3 bolts attach the roll pocket to the side rail.")
    add(shoulder["idler"], ["motors", "roll"], (49, 0, 0), full=RAIL_OFFSET,
        label="Roll idler pin", note="The opposite end of the roll carrier has its own support.")

    carrier = (shoulder["carrier"][0], shoulder["carrier"][1], "#344750")
    add(carrier, ["motors"], full=LEG_OFFSET)
    add(carrier, ["roll"], (31, 0, 0), label="Rotating carrier",
        note="The roll horn turns the carrier. Its opposite end rides on the idler.")
    add(carrier, ["pitch"], label="Hip servo pocket",
        note="The hip motor bolts by its ears into the inside of the roll carrier.")

    thigh = knee["parts"]["thigh"]
    shin = stand(knee["parts"]["shin"])
    foot_name, foot, foot_color = knee["foot"]
    add(("Upper leg", thigh, THIGH_COLOR), ["motors"], full=LEG_OFFSET, smooth_angle=34)
    add(("Lower leg and knee servo pocket", shin, SHIN_COLOR), ["motors"], full=LEG_OFFSET, smooth_angle=34)
    add((foot_name, stand(foot), foot_color), ["motors"], full=LEG_OFFSET, smooth_angle=30)

    pitch_top = thigh ^ box(40, -130, -73, 92, 53, 86)
    add(("Upper leg with hip horn flange", pitch_top, THIGH_COLOR), ["pitch"], (0, -35, 0),
        label="Upper-leg horn flange", note="Two M1.4 screws fasten the stock horn to the upper leg.")
    knee_top = thigh ^ box(0, -155, -144, 103, 104, 76)
    add(("Upper leg and outboard knee cheek", knee_top, THIGH_COLOR), ["knee"], (0, -36, 0),
        label="Thigh holds the horn", note="The cheek wraps around to the outside of the knee and captures the stock horn.")
    knee_shin = shin ^ box(4, -150, -164, 117, 85, 87)
    add(("Lower leg with knee servo pocket", knee_shin, SHIN_COLOR), ["knee"], (0, 0, -12),
        label="Knee servo pocket", note="The servo case fits into the lower leg and turns with it.")
    motor_specs = (
        ("roll", "DM996 roll servo", shoulder["roll"], shoulder["roll_case_fasteners"], RAIL_OFFSET),
        ("pitch", "DM996 hip servo", shoulder["hip"], shoulder["hip_case_fasteners"], LEG_OFFSET),
        ("knee", "DM996 knee servo", knee,
         [(name, stand(solid), color) for name, solid, color in knee["case_fasteners"]], LEG_OFFSET),
    )
    for scene, caption, spec, fasteners, full in motor_specs:
        start = len(records)
        def place(solid):
            return locate(spec["place"](solid))

        def place_case(solid):
            return locate(stand(spec["place"](solid)))

        x, y, z = spec["origin"]
        servo_stack(records, scene, caption, place, spec["axis"], (x+DX,y-DY,z), spec["adapter_thickness"],
                    case_place=place_case if scene == "knee" else None)
        for record in records[start:]:
            record["fullOffset"] = full
            if scene == "roll":
                record.pop("overviewLabel", None)
        for part, travel in zip(fasteners, (50, 40, -26)):
            add((f"{caption} · {part[0]}", part[1], part[2]), ["motors", scene],
                mul(spec["axis"], travel), full=full,
                note="Four M3 fasteners secure the servo by its mounting ears.")
    return records


def body_records(chassis, panels):
    new_assembly = chassis + extended_hood_parts() + [
        (key, solid.translate((DX, 0, 0)), color) for key, solid, color in camera_parts() + camera_proxy()
    ]
    updated = {PARTS[key][0]: mesh_record(*PARTS[key], [solid]) for key, solid, _ in new_assembly}
    result = [updated.get(record["name"], record) for record in json.loads(BODY_DATA.read_text())
              if record["group"] != "leg"]
    side_parts = []
    for name, solid, color in panels:
        if "screw" in name.lower():
            front, rear = solid.split_by_plane((1, 0, 0), 0)
            side_parts.extend((f"{end} side panel screws", part, color, True)
                              for end, part in (("front", front), ("rear", rear)))
        else:
            side_parts.append((name.removeprefix("Right "), solid, color, False))
    for name, solid, color, screws in side_parts:
        for label, side in (("Right", -1), ("Left", 1)):
            part = solid if side < 0 else solid.mirror((0, 1, 0))
            x = 15 if part.bounding_box()[0] >= 0 else -15
            offset = (x, side * (51 if screws else 39), 7)
            record = mesh_record(f"{label} {name}", "side panels", "cad", color, offset, [part])
            record["scenes"] = []
            record["fullOffset"] = offset
            record["note"] = ("Two M3 screws secure this cover to the fixed servo mount." if screws
                              else "Removable body side panels cover the roll servos.")
            result.append(record)
    return result


def build():
    chassis = extended_chassis_parts()
    panels = side_panel()
    body = body_records(chassis, panels)
    front = next(solid for name, solid, _ in chassis if name == "Chassis_front")
    drivetrain = drive_records(front, panels)
    for part in drivetrain:
        if "fullOffset" not in part:
            continue
        x, y, z = part["fullOffset"]
        part["copies"] = [
            (corner, dx, side, (-x if dx else x, side*y, z))
            for corner, dx, side in OTHER_CORNERS
        ]
    data = json.dumps(body + drivetrain, separators=(",", ":")).encode()
    bundle = base64.b64encode(gzip.compress(data, mtime=0)).decode("ascii")
    fragment = (BASE / "exploded_compact.fragment").read_text()
    assert fragment.count("__CAD_MESH_DATA__") == 1
    html = fragment.replace("__CAD_MESH_DATA__", bundle)
    if len(html.encode()) >= 1_000_000:
        raise ValueError(f"Fragment size {len(html.encode()):,} bytes exceeds 1 MB")
    return html


if __name__ == "__main__":
    output = Path(sys.argv[1])
    output.write_text(build())
    print(f"{output} ({output.stat().st_size:,} bytes)")
