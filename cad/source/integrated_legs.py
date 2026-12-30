"""Original structural leg profiles drawn around the DM996 servo envelopes."""

from math import cos, radians, sin

import manifold3d as mf

from body import box, united
from compact_knee import _SHIN_MOTOR_CENTER, axial_cylinder, case_fasteners, knee_travel_relief, place_shin_motor
from compact_shoulder import HIP_ORIGIN, HIP_THICKNESS, hip_place
from dm996_joint_layout import ADAPTER_THICKNESS, printable_horn_pad
from dm996_visual import EAR_BOLTS, HORN_PAIR
from legs import FOOT, ROLL_Y, SHIN_LANE, SHIN_LENGTH, THIGH_LENGTH, THIGH_Y
from legs import at_link, bezier_outline, rounded_outline


def standing_endpoint(origin, length, angle):
    x, y, z = origin
    slope = radians(angle)
    return x + length*cos(slope), y, z - length*sin(slope)


THIGH_START = (HIP_ORIGIN[0], -ROLL_Y-THIGH_Y, HIP_ORIGIN[2])
KNEE = standing_endpoint(THIGH_START, THIGH_LENGTH, 118)
SHIN_START = (KNEE[0], KNEE[1]-SHIN_LANE, KNEE[2])
TOE = standing_endpoint(SHIN_START, SHIN_LENGTH, 26)


def thigh_web(reference_thigh):
    """Taper the broad hip face down into the knee cheek."""
    outline = bezier_outline((-14, 0), [
        ((-14, -8), (-7, -14.5), (2, -14.5)),
        ((21, -14), (57, -10), (81, -9)),
        ((94, -8.5), (99, -9), (110, -9)),
        ((117, -9), (119, -4), (119, 2)),
        ((119, 8), (115, 13), (109, 13)),
        ((96, 13), (86, 10.5), (74, 10.8)),
        ((50, 11.3), (20, 16), (4, 17)),
        ((-6, 18), (-14, 11), (-14, 0)),
    ], steps=9)
    web = rounded_outline(outline, (THIGH_LENGTH/2, 1), 8.6).translate((0, 0, -1.0))
    shell = at_link(web, THIGH_START, KNEE)
    mounting_zone = hip_place(box(-11.2, -11.2, -.05, 22.4, 22.4, HIP_THICKNESS+1))
    flange = reference_thigh ^ mounting_zone
    openings = [axial_cylinder(u, 0, HIP_THICKNESS, 32, radius)
                for u, radius in ((0, 3.1), (HORN_PAIR[0], 1.8), (HORN_PAIR[1], 1.8))]
    openings += [axial_cylinder(u, 0, -.1, HIP_THICKNESS+.1, .93) for u in HORN_PAIR]
    bores = hip_place(united(openings))
    return (shell + flange) - bores


def thigh_knee_cheek(thigh):
    """Bring the side wall outward to the horn along a rounded bridge."""
    def oval(x, y, width, height, z, thickness):
        section = mf.CrossSection.circle(1, 32).scale((width/2, height/2)).translate((x, y))
        return section.extrude(thickness).translate((0, 0, z))

    bridge = mf.Manifold.batch_hull([
        oval(-3.2, -26, 19.5, 18, -26, 2.8),
        oval(-2.8, -22, 19.5, 15.5, -17, 2.9),
        oval(-1.9, -19, 20, 14.6, -7, 2.8),
        oval(-1, -15.4, 21, 16.5, -.05, ADAPTER_THICKNESS+.07),
    ])
    flange = printable_horn_pad()
    # Preserve a flat bearing face for the washers. Driver clearance begins
    # above that face and only the smaller bolt holes pass through it.
    access = [axial_cylinder(u, 0, -.15, 5, r)
              for u, r in ((0, 3.0), (HORN_PAIR[0], .93), (HORN_PAIR[1], .93))]
    access += [axial_cylinder(u, 0, ADAPTER_THICKNESS, 8, 1.8) for u in HORN_PAIR]
    horn_seat = axial_cylinder(0, 0, -3.25, 0, 10.12)
    return (thigh + place_shin_motor(bridge + flange)) - place_shin_motor(united([horn_seat, *access]))


def shin_web():
    """Continuous lower leg from the wide motor pocket to the narrow ankle."""
    outline = bezier_outline((-19, 0), [
        ((-19, -9), (-13, -15.5), (-4, -15.5)),
        ((7, -15.5), (23, -14), (40, -13)),
        ((53, -11), (63, -8.5), (79, -7)),
        ((96, -6), (106, -5.5), (117, -5.5)),
        ((122, -5.5), (124, -2), (124, 2)),
        ((124, 6), (121, 8), (117, 8)),
        ((103, 8), (86, 8), (72, 9.2)),
        ((56, 10.5), (44, 14.4), (31, 15.3)),
        ((15, 16.5), (1, 16), (-7, 15.5)),
        ((-15, 15), (-19, 7), (-19, 0)),
    ], steps=9)
    web = rounded_outline(outline, (SHIN_LENGTH/2, 0), 7.8).translate((0, 0, -.1))
    return at_link(web, SHIN_START, TOE)


def shin_cradle(blank):
    """Blend the inboard mounting ears into the knee lobe."""
    outline = bezier_outline((-44, 0), [
        ((-44, -8), (-38, -14.1), (-29, -14.5)),
        ((-15, -14.7), (3, -15.5), (12, -14.5)),
        ((18, -13.5), (21, -6), (21, 0)),
        ((21, 6), (17, 13), (11, 14.5)),
        ((1, 16), (-19, 15.4), (-32, 14.4)),
        ((-40, 13.5), (-44, 7), (-44, 0)),
    ], steps=9)
    rim = rounded_outline(outline, (-11, 0), 10.6).translate((0, 0, -10.8))
    insertion = box(-38.2, -10.2, -50, 56, 20.4, 46.45)
    pads = united([box(u-4.1, -12.4, -15.5, 8.9, 24.8, 4.15) for u in (-34, 14)])
    case_waist = box(-30.4, -10, -18.5, 40.8, 20, 9)
    shell = (blank + place_shin_motor(rim) - place_shin_motor(insertion))
    shell += place_shin_motor(pads - case_waist)
    holes = [axial_cylinder(u, v, -17, -10.5, 1.7) + axial_cylinder(u, v, -11.35, 0, 3.34, sides=6)
             for u, v in EAR_BOLTS]
    cable = box(-44, -3.3, -22, 7.5, 6.6, 5.1)
    rotator = axial_cylinder(0, 0, -5.24, 1, 10.55)
    # The shaft-side face stops short of the outer horn cheek over its sweep.
    knee_face = box(-48, -26, -.78, 74, 52, 2)
    return shell - place_shin_motor(united([rotator, cable, knee_face, *holes]))


def foot_tread(shin):
    """Shape a compact rounded tread and cut its socket from the new ankle."""
    outline = bezier_outline((SHIN_LENGTH-8, 0), [
        ((SHIN_LENGTH-8, -7), (SHIN_LENGTH-4, -12), (SHIN_LENGTH+3, -12)),
        ((SHIN_LENGTH+11, -12), (SHIN_LENGTH+16, -7), (SHIN_LENGTH+16, -1)),
        ((SHIN_LENGTH+16, 6.5), (SHIN_LENGTH+12, 10), (SHIN_LENGTH+5, 10)),
        ((SHIN_LENGTH-3, 10), (SHIN_LENGTH-8, 6), (SHIN_LENGTH-8, 0)),
    ], steps=8)
    tread = rounded_outline(outline, (SHIN_LENGTH+4, -1), 10)
    socket = united([shin.translate((0, dy, 0)) for dy in (-.14, 0, .14)])
    return ('Front-right foot tread', at_link(tread, SHIN_START, TOE) - socket, FOOT)


def integrated_leg_layout(thigh, shin=None):
    """Publish the standing leg in the same frame as the original knee."""
    lower = shin_cradle(shin_web() if shin is None else shin)
    hardware = case_fasteners(place_shin_motor)
    upper = thigh_knee_cheek(thigh_web(thigh)) - knee_travel_relief(lower, hardware)
    return {
        "origin": _SHIN_MOTOR_CENTER,
        "axis": (0, -1, 0),
        "place": place_shin_motor,
        "parts": {"thigh": upper, "shin": lower},
        "case_fasteners": hardware,
        "adapter_thickness": ADAPTER_THICKNESS,
        "foot": foot_tread(lower),
    }
