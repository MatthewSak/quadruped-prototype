"""Inset front-right knee packaging study in the Rev E body coordinate frame."""

from math import cos, radians, sin

import manifold3d as mf

from body import box, profile, united
from dm996_joint_layout import ADAPTER_THICKNESS, printable_horn_pad
from dm996_visual import EAR_BOLTS, HORN_PAIR, servo_parts
from legs import PITCH_Z, PIVOT_X, ROLL_Y, ROLL_Z, SHIN_LANE, THIGH_LENGTH, THIGH_Y, leg_parts


_THIGH_ANGLE = radians(118)
_LINK_X = cos(_THIGH_ANGLE)
_LINK_Z = -sin(_THIGH_ANGLE)
_AXIS = (0, -1, 0)
_CENTER = (
    PIVOT_X + THIGH_LENGTH * _LINK_X,
    -ROLL_Y - THIGH_Y - SHIN_LANE + 6.5 + ADAPTER_THICKNESS,
    ROLL_Z + PITCH_Z + THIGH_LENGTH * _LINK_Z,
)
_SHIN_ANGLE = radians(26)
_SHIN_MOTOR_X = -cos(_SHIN_ANGLE)
_SHIN_MOTOR_Z = sin(_SHIN_ANGLE)
_SHIN_MOTOR_CENTER = (_CENTER[0], -127, _CENTER[2])


def place_knee(solid):
    """Map a stock-model solid into the knee with its shaft facing outboard."""
    x, y, z = _CENTER
    return solid.transform(((_LINK_X, -_LINK_Z, 0, x),
                            (0, 0, -1, y),
                            (_LINK_Z, _LINK_X, 0, z)))


def place_shin_motor(solid):
    """Set the motor into the inboard face of the lower leg, shaft facing out."""
    x, y, z = _SHIN_MOTOR_CENTER
    return solid.transform(((_SHIN_MOTOR_X, -_SHIN_MOTOR_Z, 0, x),
                            (0, 0, -1, y),
                            (_SHIN_MOTOR_Z, _SHIN_MOTOR_X, 0, z)))


def shin_local(solid):
    """Map a chassis-frame solid back to the standing knee-servo frame."""
    x, y, z = _SHIN_MOTOR_CENTER
    return solid.transform(((_SHIN_MOTOR_X, 0, _SHIN_MOTOR_Z,
                             -_SHIN_MOTOR_X*x - _SHIN_MOTOR_Z*z),
                            (-_SHIN_MOTOR_Z, 0, _SHIN_MOTOR_X,
                             _SHIN_MOTOR_Z*x - _SHIN_MOTOR_X*z),
                            (0, -1, 0, y)))


def axial_cylinder(x, y, lower, upper, radius, sides=32):
    return mf.Manifold.cylinder(upper-lower, radius, circular_segments=sides).translate((x, y, lower))


def inset_cradle(link, place=place_knee):
    """Form an inboard-opening servo pocket with a continuous outer rim."""
    # The outside strip follows the leg, with enough material around the
    # 19 mm case and around the exposed round horn at the end.
    cheek = profile(((-43, -8), (-38, -13.6), (-11, -13.6), (3, -14.5),
                     (15.5, -12), (19.5, -7.5), (19.5, 7.5), (15, 12.4),
                     (3, 14.5), (-14, 13.7), (-37, 13.4), (-43, 8.3)))
    outer = cheek.extrude(20).translate((0, 0, -21.2))
    insertion = box(-38.2, -10.2, -49, 56, 20.4, 45.45)
    # The M3 pads sit ahead of the motor ears. The motor can then be
    # inserted and removed from the inside face of its link.
    pads = united([box(x-4.1, -12.85, -15.5, 8.9, 25.7, 4.15)
                   for x in (-34, 14)])
    endwise_body_clearance = box(-30.4, -10, -18.5, 40.8, 20, 9)
    pad_rails = pads - endwise_body_clearance
    restored_rails = place(pad_rails)
    cradle = (link + place(outer) - place(insertion)) + restored_rails
    rotating_cut = axial_cylinder(0, 0, -5.24, 1, 10.55)
    ear_holes = []
    for x, y in EAR_BOLTS:
        ear_holes.extend((axial_cylinder(x, y, -17, -10.5, 1.7),
                          axial_cylinder(x, y, -11.35, 0, 3.34, sides=6)))
    # A short bevel-like wire exit is provided on the inside rim at the
    # tail of the case, outside the M3 ears and their sockets.
    wire_exit = box(-43.5, -3.3, -21.6, 7.5, 6.6, 5)
    return cradle - place(united([rotating_cut, wire_exit, *ear_holes]))


def driven_shin(shin):
    """Fuse a horn flange to the shin and preserve outward tool access."""
    bores = [axial_cylinder(x, 0, ADAPTER_THICKNESS, 23, r)
             for x, r in ((HORN_PAIR[0], 2.25), (0, 3.0), (HORN_PAIR[1], 2.25))]
    return (shin + place_knee(printable_horn_pad())) - place_knee(united(bores))


def case_fasteners(place=place_knee):
    """M3 case clamps with head access from the inside face."""
    screws, washers, nuts = [], [], []
    for x, y in EAR_BOLTS:
        head = axial_cylinder(x, y, -20.6, -18.7, 2.55)
        driver = axial_cylinder(x, y, -20.7, -19.6, 1.05, sides=6)
        shaft = axial_cylinder(x, y, -18.72, -8.7, 1.47)
        screws.append((head + shaft) - driver)
        outer = axial_cylinder(x, y, -18.7, -18.2, 2.75)
        inner = axial_cylinder(x, y, -18.8, -18.1, 1.54)
        washers.append(outer - inner)
        hex_outer = axial_cylinder(x, y, -11.35, -9.05, 3.11, sides=6)
        hex_inner = axial_cylinder(x, y, -11.4, -9.0, 1.5)
        nuts.append(hex_outer - hex_inner)
    return [("M3 knee case screws", place(united(screws)), "#b9c3c8"),
            ("M3 knee case washers", place(united(washers)), "#9bacb5"),
            ("M3 knee case nuts", place(united(nuts)), "#a2aeb4")]


def knee_layout(thigh=None, shin=None):
    """Return frame, transform and hardware for the inset-knee concept."""
    if thigh is None or shin is None:
        originals = {name: solid for name,solid,_ in leg_parts()}
        if thigh is None:
            thigh = originals["front_right_thigh"]
        if shin is None:
            shin = originals["front_right_shin"]
    return {"origin": _CENTER, "axis": _AXIS, "place": place_knee,
            "parts": {"thigh": inset_cradle(thigh), "shin": driven_shin(shin)},
            "case_fasteners": case_fasteners(), "adapter_thickness": ADAPTER_THICKNESS}


def horn_cheek(thigh):
    """The upper link bridges past the motor and holds the stock horn outboard."""
    # Local -Y points back toward the hip, away from the motor case. The
    # inboard and outboard sections form one tapered fork cheek.
    anchor = box(-7, -34, -27, 14, 16, 4.2)
    tip = box(-8, -26, -.07, 16, 17, ADAPTER_THICKNESS+.07)
    bridge = mf.Manifold.batch_hull([anchor, tip])
    outer_neck = profile(((-8,-28), (8,-28), (6,-17), (5,-8), (-5,-8),(-6,-17)))
    outer_neck = outer_neck.extrude(ADAPTER_THICKNESS)
    flanged = place_shin_motor(bridge + outer_neck + printable_horn_pad())
    # Clear the shin's pocket, the motor shoulder and the disc. Removing
    # this material makes the distal thigh an actual wraparound cheek.
    joint_relief = box(-19, -15.1, -46, 36, 30.2, 46)
    washer_clearance = [axial_cylinder(x, 0, ADAPTER_THICKNESS, 5, 1.58) for x in HORN_PAIR]
    return (thigh + flanged) - place_shin_motor(united([joint_relief,*washer_clearance]))


def knee_travel_relief(shin, hardware):
    """Clear the rotating parts around standing in four depth bands."""
    actuator = [solid for name, solid, _ in servo_parts()
                if not name.startswith(("Stock", "Original"))]
    moving_parts = united([shin_local(shin),
                           *(shin_local(solid) for _, solid, _ in hardware), *actuator])
    relief = []
    for lower, upper in ((-47, -22), (-22, -14), (-14, -8), (-8, -.5)):
        band = moving_parts ^ box(-60, -30, lower, 90, 60, upper-lower)
        section = mf.CrossSection(band.project().to_polygons(), mf.FillRule.Positive)
        swept = mf.CrossSection.batch_hull([section.rotate(angle)
                                            for angle in range(-35, 36, 2)]).offset(.5)
        relief.append(swept.extrude(upper-lower+.05).translate((0, 0, lower-.025)))
    return place_shin_motor(united(relief))


def shin_motor_layout(thigh=None, shin=None):
    """The lower leg carries its motor; the upper leg captures the horn."""
    if thigh is None or shin is None:
        originals = {name: solid for name,solid,_ in leg_parts()}
        if thigh is None:
            thigh = originals["front_right_thigh"]
        if shin is None:
            shin = originals["front_right_shin"]
    lower = inset_cradle(shin, place_shin_motor)
    hardware = case_fasteners(place_shin_motor)
    upper = horn_cheek(thigh) - knee_travel_relief(lower, hardware)
    return {"origin": _SHIN_MOTOR_CENTER, "axis": _AXIS, "place": place_shin_motor,
            "parts": {"thigh": upper, "shin": lower},
            "case_fasteners": hardware, "adapter_thickness": ADAPTER_THICKNESS}
