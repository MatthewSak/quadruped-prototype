"""Rev E plus a proposed DM996 drivetrain, for the assembly illustration only."""

import base64
import gzip
import json
from pathlib import Path

from body import box
from dm996_body_mount import ROLL_FACE, mounted_roll, shoulder_mount_parts
from dm996_joint_layout import ADAPTER_THICKNESS, ear_mount_fasteners, joint_specs, pose_local, powered_right_leg_parts
from dm996_visual import joint_hardware_parts, servo_parts
from exploded_data import OUTPUT as BODY_DATA, mesh_record
from legs import leg_parts
from print_chassis import split_chassis_parts


BASE = Path(__file__).resolve().parent
HORN_NOTE = "Stock round horn with 15 mm nominal spacing, selected from the four-dot coupon reported to fit."
M1_NOTE = "Two M1.4 × 8 mm screws pass through the printed flange and the horn into the M1.4 nuts."
NUT_NOTE = "Nuts sit behind the stock horn. Check clearance to the servo case on the bench."
CASE_NOTE = "DM996 illustration based on the stock shape. Case and ear dimensions are approximate."
CENTER_NOTE = "The original center screw holds the stock horn on the splined output."
BRACKET_NOTE = "Proposed printed support. Fit, travel and load testing are pending."


def mul(vector, value):
    return [x*value for x in vector]


def add_drive(records, part, scenes, offset, *, label=None, overview_label=None,
              overview_offset=None, note=None, axis_guide=None, smooth_angle=None):
    name, solid, color = part
    result = mesh_record(name, scenes[-1], "concept", color, offset, [solid], smooth_angle=smooth_angle)
    result.update(scenes=scenes)
    for key, value in (("detailLabel", label), ("overviewLabel", overview_label),
                       ("overviewOffset", overview_offset), ("note", note), ("axisGuide", axis_guide)):
        if value is not None:
            result[key] = value
    records.append(result)


def servo_stack(records, joint, caption, place, axis, face, plate_thickness, *, case_place=None):
    scenes = ["motors", joint]
    for part in servo_parts():
        name, solid, color = part
        position = place
        if name.startswith("Stock"):
            travel, overview, tag, note = 5, 0, "Stock plastic horn", HORN_NOTE
        elif name.startswith("Original"):
            travel, overview, tag, note = 55, 2, "Original center screw", CENTER_NOTE
        elif "spline" in name:
            travel, overview, tag, note = -39, -18, "Brass output spline", "The horn slides onto the output spline."
        else:
            travel, overview, tag, note = -39, -18, None, CASE_NOTE
            position = case_place or place
        primary = name == "DM996 housing and mounting ears"
        if primary:
            tag = "DM996 motor"
        add_drive(records, (f"{caption} · {name}",position(solid),color), scenes, mul(axis,travel),
                  label=tag, overview_label=caption if primary else None,
                  overview_offset=mul(axis,overview), note=note,
                  axis_guide=face if name.startswith("Stock") else None)

    for part, travel, tag, note in zip(joint_hardware_parts(plate_thickness), (83, 65, -14),
                                  ("2 × M1.4 screws", None, "2 × M1.4 nuts"),
                                  (M1_NOTE,"Two flat washers spread load at the printed flange.",NUT_NOTE)):
        name, solid, color = part
        add_drive(records, (f"{caption} · {name}",place(solid),color), scenes, mul(axis,travel),
                  label=tag, overview_offset=mul(axis,0), note=note)


def drive_layout():
    records = []
    legs = {name:(solid,color) for name,solid,color in leg_parts()}
    chassis = next(solid for name,solid,_ in split_chassis_parts() if name=="Chassis_front")
    roll = {name:(solid,color) for name,solid,color in shoulder_mount_parts()}
    roll_scenes = ["motors", "roll"]
    add_drive(records, ("Front chassis half",chassis,"#455860"), ["motors"], [0,0,0],
              note="Existing front chassis and side rail at the reference corner.")
    chassis_excerpt = chassis ^ box(63,-64,-2,92,45,52)
    add_drive(records, ("Chassis side rail",chassis_excerpt,"#455860"), ["roll"], [0,19,0],
              label="Chassis rail", note="The saddle attaches at the two existing side rail holes.")
    for name,(solid,color) in roll.items():
        if name.startswith("Roll carrier"):
            continue
        travel = [0,0,0]
        tag = None
        if name.startswith("Side-rail"):
            tag = "Rail-mounted saddle"
        elif name.startswith("Chassis mounting"):
            travel = [0,42,0]
        elif name.startswith("Servo ear"):
            travel = [12,-14,0]
        add_drive(records, (name,solid,color), roll_scenes, travel, label=tag,
                  overview_offset=[0,0,0], note=BRACKET_NOTE)

    roll_axis = [-1,0,0]
    servo_stack(records, "roll", "Body roll", mounted_roll, roll_axis, ROLL_FACE, 3.6)

    joints = joint_specs()
    pitch_axis = [0,1,0]
    for key,scene,label in (("hip","pitch","Hip pitch"),("knee","knee","Knee")):
        origin = joints[key]["origin"]
        def place(solid, origin=origin):
            return pose_local(solid,origin)
        servo_stack(records, scene, label, place, pitch_axis, origin, ADAPTER_THICKNESS)
        hardware_offsets = [50,40,-29]
        for (name,solid,color), travel in zip(ear_mount_fasteners(),hardware_offsets):
            add_drive(records, (f"{label} · {name}",place(solid),color), ["motors",scene],
                      mul(pitch_axis,travel), overview_offset=[0,0,0],
                      note="M3 hardware holds the servo case by its four ears.")

    roll_with_face, carrier_color = roll["Roll carrier with horn face"]
    powered = list(powered_right_leg_parts(roll_with_face))
    integrated_carrier = powered[0][1]
    thigh, shin = powered[1][1], powered[2][1]
    for name, solid, color in (("Roll carrier and hip saddle",integrated_carrier,carrier_color),
                               powered[1],powered[2],("Front right foot",*legs["front_right_foot"])):
        add_drive(records, (name,solid,color), ["motors"], [0,0,0], note=BRACKET_NOTE)

    add_drive(records, ("Printed roll carrier",roll_with_face,carrier_color), ["roll"], mul(roll_axis,35),
              label="Printed roll carrier", note="The printed flange and roll carrier turn with the stock horn.")
    add_drive(records, ("Roll carrier and hip saddle",integrated_carrier,carrier_color), ["pitch"], [0,0,0],
              label="Roll carrier + saddle", note="The hip motor case attaches to the saddle in the roll carrier.")
    pitch_excerpt = thigh ^ box(61,-125,-62,77,55,90)
    add_drive(records, ("Thigh and printed horn flange",pitch_excerpt,powered[1][2]), ["pitch"], [0,36,0],
              label="Printed thigh flange", note="The horn face drives this flange, which is part of the thigh.")
    knee_parent = thigh ^ box(3,-210,-142,88,125,72)
    add_drive(records, ("Thigh and knee saddle",knee_parent,powered[1][2]), ["knee"], [0,0,0],
              label="Thigh + motor saddle", note="The motor case is fixed to the thigh at this joint.")
    knee_link = shin ^ box(10,-140,-150,76,38,65)
    add_drive(records, ("Shin and printed horn flange",knee_link,powered[2][2]), ["knee"], [0,36,0],
              label="Printed shin flange", note="The printed shin flange is the driven part. The center opening gives screw access.")
    return records, integrated_carrier


def build():
    body_records = json.loads(BODY_DATA.read_text())
    drive_records, _ = drive_layout()
    fragment = (BASE/"exploded_dm996.fragment").read_text()
    data = json.dumps(body_records+drive_records, separators=(",",":")).encode()
    bundle = base64.b64encode(gzip.compress(data, mtime=0)).decode("ascii")
    assert fragment.count("__CAD_MESH_DATA__")==1
    return fragment.replace("__CAD_MESH_DATA__",bundle)


if __name__=="__main__":
    import sys
    html = build()
    output = Path(sys.argv[1])
    if len(html.encode())>=1_000_000:
        raise ValueError(f"Fragment size {len(html.encode()):,} bytes exceeds limit")
    output.write_text(html)
    print(f"{output} ({len(html.encode()):,} bytes)")
