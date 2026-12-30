"""Illustrative front-right DM996 roll mount. Coordinates are body-frame mm."""

import manifold3d as mf

from body import body_parts, box, profile, united
from dm996_visual import HORN_PAIR
from legs import PIVOT_X, ROLL_Y, ROLL_Z, axis_x, axis_y, pitch_carrier


ROLL_FACE = (PIVOT_X + 11, -ROLL_Y, ROLL_Z)
ROLL_STANDOFF = ROLL_FACE[0] - 99.25
ROLL_TRANSFORM = ((0, 0, -1, ROLL_FACE[0]), (0, 1, 0, ROLL_FACE[1]),
                  (1, 0, 0, ROLL_FACE[2]))
MOUNT_COLOR = "#486c7b"
CARRIER_COLOR = "#39535e"
FASTENER_COLOR = "#a7adb1"


def mounted_roll(geometry):
    """Map the DM996 model into the right-front shoulder station."""
    return geometry.transform(ROLL_TRANSFORM)


def roll_motor_envelope():
    housing = box(-30.25, -9.75, -43.25, 40.5, 19.5, 38)
    ear_boxes = [box(x, -9.75, -18.2, 8, 19.5, 3) for x in (-37.25, 9.25)]
    return mounted_roll(united([housing, *ear_boxes]))


def rail_back_plate():
    plate = box(76, -61, -3, 31.5, 4, 30)
    # Keep 0.3 mm radial clearance around the rotating flange and stock horn.
    plate -= axis_x(10.35, 7.6, 98.2 + ROLL_STANDOFF, -ROLL_Y, ROLL_Z)
    return plate


def idler_ear():
    section = profile(((-59, 0), (-66, 0), (-78.4, 7), (-79, 16),
                       (-71, 23), (-59, 23)))
    ear = section.extrude(6).transform(((0, 0, 1, 76.25), (1, 0, 0, 0), (0, 1, 0, 0)))
    return ear - axis_x(2.2, 8, 79.25, -ROLL_Y, ROLL_Z)


def shoulder_saddle():
    top = box(117.45 + ROLL_STANDOFF, -78.1, 22.25, 4, 20.8, 9.0)
    bottom = box(117.45 + ROLL_STANDOFF, -78.1, -28.0, 4, 20.8, 9.75)
    top_rib = mf.Manifold.batch_hull([box(94, -61, 21.5, 7, 4, 5),
                                     box(118 + ROLL_STANDOFF, -68.25, 25.5, 3, 10, 5)])
    bottom_rib = mf.Manifold.batch_hull([box(94, -62, -24, 8, 5, 5),
                                        box(118 + ROLL_STANDOFF, -68.25, -26.5, 3, 10, 6)])
    down_stay = box(95, -61.2, -23, 7, 4.2, 23.5)
    mount = united([rail_back_plate(), idler_ear(), top, bottom, top_rib, bottom_rib, down_stay])
    mount -= roll_motor_envelope()
    mount -= axis_x(10.35, 8.1, 98.1 + ROLL_STANDOFF, -ROLL_Y, ROLL_Z)
    for x in (PIVOT_X - 9, PIVOT_X + 9):
        mount -= axis_y(1.75, 9, x, -59, ROLL_Z)
    for y in (-73, -63):
        for z in (-22, 26):
            mount -= axis_x(1.65, 12, 119 + ROLL_STANDOFF, y, z)
            mount -= axis_x(2.98, 4.6, 112.9 + ROLL_STANDOFF, y, z)
    # Fit to the tapered outside of the existing front rail.
    return mount - body_parts()[0][1]


def roll_carrier():
    x, y, z = ROLL_FACE
    carrier = pitch_carrier().translate((PIVOT_X, ROLL_Y, ROLL_Z)).mirror((0, 1, 0))
    face = axis_x(10, 3.6, x - 1.8, y, z)
    neck = axis_x(5.4, ROLL_STANDOFF+.3, x-3.6-ROLL_STANDOFF*.5+.05, y, z)
    root = carrier + neck + face
    # The selected opposed horn pair runs along Z after the servo transform.
    root -= axis_x(2.65, 5.3, x - 1.5, y, z)
    for offset in HORN_PAIR:
        hole_z = z + offset
        root -= axis_x(.9, 5.4, x - 1.8, y, hole_z)
        root -= axis_x(1.65, 1.2, x - 4.3, y, hole_z)
    # Reference clearance for the forward rail screw alongside the flange.
    root -= box(x-3.65, -60.85, z-3.2, 3.75, 4.2, 6.4)
    return root


def chassis_mount_hardware():
    parts = []
    for z in (-22, 26):
        for y in (-73, -63):
            screw = axis_x(1.48, 8.8, 118.18, y, z)
            head = axis_x(2.5, 1.5, 113.03, y, z)
            washer = axis_x(2.85, .65, 114.11, y, z) - axis_x(1.55, 1, 114.11, y, z)
            nut = axis_x(3.03, 1.3, 122.12, y, z, 6) - axis_x(1.48, 2, 122.12, y, z)
            parts.extend([screw + head, washer, nut])
    return united(parts).translate((ROLL_STANDOFF, 0, 0))


def shoulder_mount_parts():
    """A display-only replacement for the Rev E front-right roll clevis and carrier."""
    idler_pin = axis_x(2.08, 19.4, 84.1, -ROLL_Y, ROLL_Z)
    side_bolts = []
    for x in (PIVOT_X - 9, PIVOT_X + 9):
        bolt = axis_y(1.47, 15.4, x, -53.0, ROLL_Z)
        head = axis_y(2.65, 1.4, x, -44.6, ROLL_Z)
        side_bolts.append(bolt + head)
    return [
        ("Side-rail servo saddle", shoulder_saddle(), MOUNT_COLOR),
        ("Roll carrier with horn face", roll_carrier(), CARRIER_COLOR),
        ("Roll idler pin", idler_pin, FASTENER_COLOR),
        ("Chassis mounting screws", united(side_bolts), FASTENER_COLOR),
        ("Servo ear bolts, nuts and washers", chassis_mount_hardware(), FASTENER_COLOR),
    ]
