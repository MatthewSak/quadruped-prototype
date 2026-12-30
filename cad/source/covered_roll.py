"""Removable shoulder shell over the fixed front-right DM996 roll servo."""

import manifold3d as mf

from body import box, united
from compact_shoulder import ROLL_ORIGIN, shoulder_layout
from legs import axis_x, axis_y


SCREW_X = 57.9
SCREW_Z = (5.5, 37.5)
SHELL_COLOR = "#d3ddd6"
METAL = "#a7adb1"


def rounded_profile(x, y, z, length, height, radius):
    """A thin rounded XZ profile for blending the outside of the cover."""
    section = mf.CrossSection.square((length-2*radius, height-2*radius))
    section = section.offset(radius, circular_segments=32).translate((x+radius, z+radius))
    return section.extrude(.08).rotate((90, 0, 0)).translate((0, y+.08, 0))


def shell_shape():
    """Thin faceted cover with its inboard and output-side openings."""
    outer = mf.Manifold.batch_hull([
        rounded_profile(37.1, -86.2, -2.5, 35.6, 48.0, 4.4),
        box(30.4, -82.8, -9.1, 48.2, 1.0, 61.2),
        box(31.0, -57.3, -8.5, 47.0, .08, 60.0),
    ])
    cavity = mf.Manifold.batch_hull([
        rounded_profile(36.5, -84.4, -3.2, 37.0, 49.9, 4.4),
        box(32.2, -82.2, -7.4, 44.7, .8, 57.9),
        box(32.7, -55.2, -7.0, 43.7, .08, 57.0),
    ])
    x, y, z = ROLL_ORIGIN
    # Open toward the robot as well as along the roll axis so the shell
    # can lift straight off to the side without taking the leg apart.
    nose_notch = axis_x(11.8, 7, x, y, z) + box(x-3.5, y, z-11.8, 7, 17, 23.6)
    # A lower aft opening gives the servo lead a route toward the rail.
    cable_notch = box(29.0, -67.1, -10, 6.5, 12.5, 15.0)
    rail_notch = box(75.8, -62.1, 23.3, 4.2, 7.0, 4.3)
    screw_holes = [axis_y(1.72, 12, SCREW_X, -83.5, seat) for seat in SCREW_Z]
    shell = outer - cavity - united([nose_notch, cable_notch, rail_notch, *screw_holes])
    # Chamfer the lower nose for clearance to the hip on side removal.
    scale = 2 ** -.5
    return shell.trim_by_plane((-scale, 0, scale), -79.7 * scale)


def covered_saddle(saddle):
    """Add cover bosses to the rail pocket, using inside-loaded M3 nuts."""
    bosses = [axis_y(4.2, 6.55, SCREW_X, -81.10, z) for z in SCREW_Z]
    screw_holes = [axis_y(1.68, 9.6, SCREW_X, -81.25, z) for z in SCREW_Z]
    nut_recesses = [axis_y(3.32, 3.9, SCREW_X, -78.65, z, sides=6) for z in SCREW_Z]
    return saddle + united(bosses) - united(screw_holes + nut_recesses)


def cover_hardware():
    screws, nuts = [], []
    for z in SCREW_Z:
        screw = axis_y(1.47, 8.0, SCREW_X, -82.2, z)
        head = axis_y(2.7, 1.6, SCREW_X, -87.0, z)
        drive = axis_y(1.22, .6, SCREW_X, -87.65, z, sides=6)
        nut = axis_y(3.13, 2.3, SCREW_X, -79.42, z, sides=6)
        bore = axis_y(1.52, 2.6, SCREW_X, -79.42, z)
        screws.append(screw + head - drive)
        nuts.append(nut - bore)
    return united(screws), united(nuts)


def covered_shoulder_layout():
    """Return the existing shoulder with its cover, bosses and hardware."""
    layout = shoulder_layout()
    name, saddle, color = layout["roll_saddle"]
    layout["roll_saddle"] = (name, covered_saddle(saddle), color)
    layout["roll_cover"] = ("Removable shoulder cover", shell_shape(), SHELL_COLOR)
    screws, nuts = cover_hardware()
    layout["cover_fasteners"] = ("Two M3 shoulder cover screws", screws, METAL)
    layout["cover_nuts"] = ("Two M3 shoulder cover nuts", nuts, METAL)
    return layout
