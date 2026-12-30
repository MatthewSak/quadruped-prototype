"""Compound-curved removable shoulder pod for the front-right DM996."""

from math import cos, pi, sin

import manifold3d as mf

from body import box, united
from compact_shoulder import ROLL_ORIGIN
from covered_roll import METAL, SCREW_X, SCREW_Z, covered_shoulder_layout
from legs import axis_x, axis_y


SHELL_COLOR = "#415963"
SCULPT_CENTER = (62.0, 21.0)
SCREW_SEAT_Y = -89.73


def ellipse(x, z, width, height):
    outline = [(x+width*cos(i*pi/24), z+height*sin(i*pi/24)) for i in range(48)]
    return mf.CrossSection([outline])


def pod_profile():
    """The high shoulder over the case tapers to the low roll axis."""
    return mf.CrossSection.batch_hull([
        ellipse(42, 16, 14, 23), ellipse(42, 34, 14, 13),
        ellipse(59, 23, 24, 32), ellipse(78, 20, 22, 23),
        ellipse(97, 18, 17, 14),
    ])


def section_at(profile, y, sx, sz):
    x, z = SCULPT_CENTER
    contour = profile.translate((-x, -z)).scale((sx, sz)).translate((x, z))
    return contour.extrude(.035).rotate((90, 0, 0)).translate((0, y+.035, 0))


def loft(profile, stations):
    return mf.Manifold.batch_hull([section_at(profile, *station) for station in stations])


def shoulder_pod():
    profile = pod_profile()
    outer = loft(profile, [(-57.65, .96, .93), (-63, 1, 1), (-77.8, 1, 1),
                           (-82.3, .985, .975), (-85.4, .95, .925),
                           (-87.9, .865, .815), (-89.2, .72, .65),
                           (-89.7, .52, .44), (-89.9, .17, .14)])
    cavity = loft(profile.offset(-1.65), [(-55.8, .99, .98), (-63, 1, 1),
                   (-76.6, 1, 1), (-80.7, .985, .975), (-83.8, .95, .925),
                   (-86.3, .865, .815), (-87.6, .72, .65),
                   (-88.1, .52, .44), (-88.3, .17, .14)])

    # A sculpted opening leaves the roll spindle visible and clears the carrier.
    opening = mf.CrossSection([[(70, -28), (125, -28), (125, 32), (108, 35),
                                (98, 35), (90, 31), (81, 25), (74, 14)]])
    arch = opening.extrude(45).rotate((90, 0, 0)).translate((0, -49, 0))
    roll_relief = ellipse(88, 34.8, 14, 9.3).extrude(12)
    roll_relief = roll_relief.rotate((90, 0, 0)).translate((0, -81, 0))
    x, y, z = ROLL_ORIGIN
    spindle = axis_x(11.8, 22, x+7, y, z) + box(x-4, y, z-12, 22, 19, 24)
    lead = box(25, -67.4, -13, 13, 13, 16)
    screw_holes = [axis_y(1.72, 18, SCREW_X, -85.2, height) for height in SCREW_Z]
    seats = [axis_y(3.6, .55, SCREW_X, SCREW_SEAT_Y+.275, height) for height in SCREW_Z]
    return outer + united(seats) - cavity - united([arch, roll_relief, spindle, lead, *screw_holes])


def cover_screws():
    screws = []
    for height in SCREW_Z:
        shaft = axis_y(1.47, 12, SCREW_X, SCREW_SEAT_Y+6, height)
        head = axis_y(2.7, 1.6, SCREW_X, SCREW_SEAT_Y-.8, height)
        drive = axis_y(1.22, .6, SCREW_X, SCREW_SEAT_Y-1.45, height, sides=6)
        screws.append(shaft + head - drive)
    return united(screws)


def integrated_shoulder_layout():
    """Existing drivetrain with a removable domed shoulder pod."""
    layout = covered_shoulder_layout()
    layout["roll_cover"] = ("Sculpted shoulder pod", shoulder_pod(), SHELL_COLOR)
    layout["cover_fasteners"] = ("Two M3 × 12 shoulder cover screws", cover_screws(), METAL)
    carrier_name, carrier, _ = layout["carrier"]
    layout["carrier"] = (carrier_name, carrier, "#344750")
    return layout
