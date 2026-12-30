"""Outboard DM996 pitch and knee mount layout for the exploded illustration.

Concept only: preserves the standing pivot axes and leaves room to inspect the horn
hardware. The new outboard brackets and access bores have not been load or travel tested.
"""

from math import cos, radians, sin

import manifold3d as mf

from body import box, united
from dm996_visual import HORN_PAIR
from legs import PIVOT_X, PITCH_Z, ROLL_Y, ROLL_Z, SHIN_LANE, THIGH_LENGTH, THIGH_Y, leg_parts


ADAPTER_THICKNESS = 3.4
ADAPTER_COLOR = "#6b93ad"
SADDLE_COLOR = "#47677e"


def joint_specs():
    """Right side (negative Y) of the front leg in Rev E standing coordinates."""
    standing = radians(118)
    hip_z = ROLL_Z + PITCH_Z
    return {
        "hip": {
            "origin": (PIVOT_X, -ROLL_Y-THIGH_Y-7.5-ADAPTER_THICKNESS, hip_z),
            "upstream": "front_right_offset_carrier", "driven": "front_right_thigh",
            "mounted_on": "Roll carrier", "actuates": "Thigh",
        },
        "knee": {
            "origin": (PIVOT_X + THIGH_LENGTH*cos(standing),
                       -ROLL_Y-THIGH_Y-SHIN_LANE-6.5-ADAPTER_THICKNESS,
                       hip_z-THIGH_LENGTH*sin(standing)),
            "upstream": "front_right_thigh", "driven": "front_right_shin",
            "mounted_on": "Thigh", "actuates": "Shin",
        },
    }


def pose_local(solid, origin):
    """Point the output shaft toward +Y, from the servo housing into the leg."""
    x, y, z = origin
    return solid.transform(((0, 1, 0, x), (0, 0, 1, y), (1, 0, 0, z)))


def axial_hole(x, y, z, height, radius):
    return mf.Manifold.cylinder(height, radius, circular_segments=32).translate((x, y, z))


def printable_horn_pad():
    """Printed horn pad with a full bearing face beneath the small screw heads."""
    pad = mf.Manifold.cylinder(ADAPTER_THICKNESS, 11.75, circular_segments=64)
    holes = [axial_hole(0, 0, -.1, 4, 3.0)]
    for x in HORN_PAIR:
        holes.append(axial_hole(x, 0, -.1, 4, .93))
    return pad - united(holes)


def driven_link_relief(solid, origin):
    """Provide top access to the two small screw heads and the original center screw."""
    bores = [axial_hole(x, 0, ADAPTER_THICKNESS, 23, r)
             for x, r in ((HORN_PAIR[0], 2.2), (0, 3.0), (HORN_PAIR[1], 2.2))]
    return solid - pose_local(united(bores), origin)


def flange_saddle(origin, upstream):
    """Make the ear plate and offset bridge that transfers torque to the parent part."""
    x, y, z = origin
    frame = box(-38, -13, -21.4, 56.9, 26, 3.2)
    opening = box(-30.45, -10.1, -22, 40.9, 20.2, 5)
    fastener_bores = [axial_hole(u, v, -22, 5, 1.7) for u in (-34, 14) for v in (-5, 5)]
    frame = pose_local(frame - opening - united(fastener_bores), origin)
    anchor_y = upstream.bounding_box()[1]+3.4
    run_y = y-21.2
    flange_bridge = box(x-5, run_y, z+17.4, 10, anchor_y-run_y, 3.8)
    return frame+flange_bridge


def joint_cad_parts():
    """Return candidate mount/support and horn pads, plus drilled link variants."""
    joints = joint_specs()
    parts = {name: (solid, color) for name, solid, color in leg_parts()}
    for key, spec in joints.items():
        origin = spec["origin"]
        upstream = parts[spec["upstream"]][0]
        driven, color = parts[spec["driven"]]
        prefix = key.capitalize()
        yield key, f"{prefix} servo flange saddle", flange_saddle(origin, upstream)-upstream, SADDLE_COLOR
        yield key, f"{prefix} printed horn adapter", pose_local(printable_horn_pad(), origin), ADAPTER_COLOR
        yield key, f"{prefix} {spec['actuates'].lower()} with screw access", driven_link_relief(driven, origin), color


def powered_right_leg_parts(roll_carrier=None):
    """Assembled functional CAD concepts, with saddles and pads formed into the links."""
    joints = joint_specs()
    parts = {name: (solid, color) for name, solid, color in leg_parts()}
    if roll_carrier is not None:
        name = "front_right_offset_carrier"
        parts[name] = roll_carrier, parts[name][1]
    for spec in joints.values():
        origin = spec["origin"]
        upstream, upstream_color = parts[spec["upstream"]]
        parts[spec["upstream"]] = upstream+flange_saddle(origin, upstream), upstream_color
        driven, driven_color = parts[spec["driven"]]
        pad = pose_local(printable_horn_pad(), origin)
        parts[spec["driven"]] = driven_link_relief(driven+pad, origin), driven_color
    labels = ("Roll carrier with integral hip servo saddle", "Thigh with hip horn flange and knee servo saddle",
              "Shin with integral knee horn flange")
    for suffix, label in zip(("offset_carrier", "thigh", "shin"), labels):
        yield label, *parts[f"front_right_{suffix}"]


def ear_mount_fasteners():
    """Illustrative independent M3 fasteners through the case ears and fixed saddle."""
    shaft_and_head, washers, nuts = [], [], []
    for x in (-34, 14):
        for y in (-5, 5):
            shaft = axial_hole(x, y, -25, 10.05, 1.47)
            head = axial_hole(x, y, -15, 1.8, 2.55)
            driver = mf.Manifold.cylinder(1.03, 1.43, circular_segments=6).translate((x, y, -14.18))
            shaft_and_head.append((shaft+head)-driver)
            washers.append(axial_hole(x, y, -15.5, .5, 2.8)-axial_hole(x, y, -15.6, .7, 1.6))
            hex_nut = mf.Manifold.cylinder(2.4, 3.1, circular_segments=6).translate((x, y, -23.8))
            nuts.append(hex_nut-axial_hole(x, y, -23.9, 2.6, 1.51))
    return [("M3 ear mounting screws", united(shaft_and_head), "#98aab2"),
            ("M3 ear mounting washers", united(washers), "#9bacb5"),
            ("M3 ear mounting nuts", united(nuts), "#98aab2")]
