"""Front-right compact DM996 shoulder concept in Rev E body coordinates."""

from math import cos, radians, sin

import manifold3d as mf

from body import box, united
from dm996_joint_layout import ear_mount_fasteners
from dm996_visual import EAR_BOLTS, HORN_PAIR
from legs import PIVOT_X, PITCH_Z, ROLL_Y, ROLL_Z, axis_x, axis_y, leg_parts, shoulder_bracket
from print_chassis import split_chassis_parts


ROLL_ORIGIN = (PIVOT_X - 15, -ROLL_Y, ROLL_Z)
HIP_ORIGIN = (PIVOT_X, -89.9, ROLL_Z + PITCH_Z)
ROLL_THICKNESS = 3.6
HIP_THICKNESS = 3.4
MOUNT_COLOR = '#47677e'
CARRIER_COLOR = '#567685'
METAL = '#a7adb1'


def roll_place(solid):
    """Output points forward. The housing extends upwards along the side rail."""
    x, y, z = ROLL_ORIGIN
    return solid.transform(((0, 0, 1, x), (0, 1, 0, y), (-1, 0, 0, z)))


def hip_place(solid):
    """Output points outboard. The body follows the inside of the upper leg."""
    x, y, z = HIP_ORIGIN
    c, s = cos(radians(62)), sin(radians(62))
    return solid.transform(((c, -s, 0, x), (0, 0, -1, y), (s, c, 0, z)))


def local_hole(x, y, z, depth, radius):
    return mf.Manifold.cylinder(depth, radius, circular_segments=36).translate((x, y, z))


def ear_frame():
    outline = mf.CrossSection.square((52, 22.8), center=True).translate((-10, 0)).offset(1.7)
    plate = outline.extrude(3.2).translate((0, 0, -21.4))
    case_window = box(-30.45, -9.95, -22, 40.9, 19.9, 5)
    ear_holes = [local_hole(x, y, -22, 6, 1.65) for x, y in EAR_BOLTS]
    return plate - case_window - united(ear_holes)


def motor_clearance(place):
    body = box(-30.45, -9.9, -43.4, 40.9, 19.8, 38.25)
    return place(body)


def stock_horn_flange(thickness):
    flange = mf.Manifold.cylinder(thickness, 10.4, circular_segments=60)
    holes = [local_hole(0, 0, -.1, thickness+.3, 3.1)]
    holes += [local_hole(x, 0, -.1, thickness+.3, .93) for x in HORN_PAIR]
    return flange-united(holes)


def roll_cradle(chassis):
    x, y, z = ROLL_ORIGIN
    wrap = roll_place(ear_frame())
    rail_plate = box(72.0, -61.55, 2, 38, 5.0, 25)
    rail_spine = box(x-20.5, -58.30, 4, 18.5, 3.25, 29)
    side_web = mf.Manifold.batch_hull([box(58.1, -57.4, 15, 5, 2.6, 11),
                                      box(76, -58, 14, 5, 2.6, 11)])
    end_idler = shoulder_bracket(PIVOT_X).mirror((0, 1, 0)) ^ box(100, -83, -4, 14, 29, 33)
    cradle = united([wrap, rail_spine, rail_plate, side_web, end_idler])
    cradle -= motor_clearance(roll_place)
    cradle -= axis_x(10.75, 28, x + 10.75, y, z)
    cradle -= box(87.35, -65, .60, 14.55, 5.70, 25)
    cradle -= box(101.85, -71.4, .80, 1.3, 11.05, 15.70)
    for bolt_x in (PIVOT_X-9, PIVOT_X+9):
        cradle -= axis_y(1.74, 12, bolt_x, -58.1, ROLL_Z)
    return cradle-chassis


def compact_carrier():
    x, y, z = ROLL_ORIGIN
    plate = roll_place(stock_horn_flange(ROLL_THICKNESS))
    shaft_hub = axis_x(7.4, 21.4, 91.45, y, z)
    frame = hip_place(ear_frame())
    # Two short ribs connect the ear plate to the roll hub above it.
    inner_rib = mf.Manifold.batch_hull([box(92, -72, 9.5, 5.5, 6.5, 5),
                                       box(92, -71.9, -3, 9, 3.3, 5.5)])
    outer_rib = mf.Manifold.batch_hull([box(97, -70.4, 7, 5.5, 5.5, 5),
                                       box(96, -71.9, -5, 6, 3.25, 6)])
    carrier = united([plate, shaft_hub, frame, inner_rib, outer_rib])
    carrier -= motor_clearance(hip_place)
    ears = [box(u, -10.1, -18.23, 8.2, 20.2, 4.3) for u in (-37.3, 9.35)]
    holes = [local_hole(u, v, -32, 24, 1.65) for u, v in EAR_BOLTS]
    pockets = [local_hole(u, v, -30, 9.32, 3.22) for u, v in EAR_BOLTS]
    pockets += [local_hole(u, v, -18.20, 6.8, 2.95) for u, v in EAR_BOLTS]
    carrier -= hip_place(united(ears+holes+pockets))
    carrier -= axis_x(3.1, 8.2, x+2, y, z)
    carrier -= axis_x(2.28, 14, 102, y, z)
    bolt_holes = [local_hole(u, 0, -.1, ROLL_THICKNESS+.2, .93) for u in HORN_PAIR]
    carrier -= roll_place(united(bolt_holes))
    access = [axis_x(1.7, 5.7, x+ROLL_THICKNESS+5.7/2, y, z-offset)
              for offset in HORN_PAIR]
    carrier -= united(access)
    # Keep the rib ahead of the idler pin clear of its fixed cheek as it rolls.
    return carrier - box(102.05, -82, -.4, 1, 21.6, 17.6)


def driven_thigh():
    name, thigh, color = next(item for item in leg_parts() if item[0] == 'front_right_thigh')
    pad = hip_place(stock_horn_flange(HIP_THICKNESS))
    driver_access = [local_hole(x, 0, HIP_THICKNESS, 18, radius)
                     for x, radius in ((0, 3.1), (HORN_PAIR[0], 1.8), (HORN_PAIR[1], 1.8))]
    driver_access += [local_hole(x, 0, -.1, HIP_THICKNESS+.2, .93) for x in HORN_PAIR]
    return ('Thigh with hip horn flange', (thigh+pad)-hip_place(united(driver_access)), color)


def shoulder_layout():
    """Posed standing geometry for the representative front-right corner."""
    chassis = next(item for item in split_chassis_parts() if item[0] == 'Chassis_front')
    rail_bolts = []
    for x in (PIVOT_X-9, PIVOT_X+9):
        rail_bolts.append(axis_y(1.48, 13.8, x, -52.85, ROLL_Z)
                          + axis_y(2.65, 1.35, x, -45.43, ROLL_Z))
    return {
        'roll': {'origin': ROLL_ORIGIN, 'axis': (1, 0, 0), 'place': roll_place,
                 'adapter_thickness': ROLL_THICKNESS},
        'hip': {'origin': HIP_ORIGIN, 'axis': (0, -1, 0), 'place': hip_place,
                'adapter_thickness': HIP_THICKNESS},
        'chassis': chassis,
        'roll_saddle': ('Side-rail servo pocket', roll_cradle(chassis[1]), MOUNT_COLOR),
        'carrier': ('Compact roll carrier with hip cradle', compact_carrier(), CARRIER_COLOR),
        'thigh': driven_thigh(),
        'rail_fasteners': ('Two M3 side-rail bolts', united(rail_bolts), METAL),
        'idler': ('Roll idler pin', axis_x(2.08, 11.5, 104.4, -ROLL_Y, ROLL_Z), METAL),
        'roll_case_fasteners': [(name, roll_place(solid), color) for name, solid, color in ear_mount_fasteners()],
        'hip_case_fasteners': [(name, hip_place(solid), color) for name, solid, color in ear_mount_fasteners()],
    }
