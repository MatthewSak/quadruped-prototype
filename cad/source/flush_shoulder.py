"""Faceted removable side covers for the wider body and its roll servos."""

import manifold3d as mf

from body import box, profile, united
from covered_roll import METAL, SCREW_X, SCREW_Z
from dimensions import BODY_LENGTH
from legs import PIVOT_X, axis_y


BODY_EXTENSION = (360.0 - BODY_LENGTH) / 2
RAIL_EXTENSION = 7.0
SIDE_COLOR = "#d3ddd6"
SEAT_Y = -93.5
WALL = 1.65
SKIN_STATIONS = (
    # X, outer Y, bottom Z, top Z, inner Y.
    (-174, -83, -5, 51, -59),
    (-164, SEAT_Y, -12, 60, -59),
    (-133, SEAT_Y, -12, 60, -59),
    (-125, -90, -7, 58, -59),
    (-114, -87, 16, 57, -59),
    (-76, -83, 16, 58, -59),
    (-61, -80, 7, 58, -59),
    (12, -80, 7, 58, -59),
    (43, -85, 2, 58, -59),
    (62, SEAT_Y, -12, 60, -59),
    (94, SEAT_Y, -12, 60, -59),
    (102, -90, 12, 57, -59),
    (134, -85, 14, 55, -59),
    (157, -75, 16, 52, -60),
    (173, -66, 19, 46, -60),
)


def slab(x, outer, low, high, inner, *, inset=0):
    """A short transverse section with a roof bevel and a turned lower edge."""
    outer += inset
    low += inset
    high -= inset
    inner += 4 if inset else 0
    depth = inner - outer
    base = profile(((outer+5, low), (outer+8, low+1),
                    (outer, low+3), (outer, high-9),
                    (outer+.35*depth, high-3), (inner, high)))
    return base.extrude(.02).transform(((0, 0, 1, x-.01),
                                       (1, 0, 0, 0), (0, 1, 0, 0)))


def side_loft(stations, *, inset=0):
    slices = [slab(*station, inset=inset) for station in stations]
    return united([mf.Manifold.batch_hull([left, right])
                   for left, right in zip(slices[:-1], slices[1:])])


def mounts():
    return [SCREW_X + shift
            for shift in (BODY_EXTENSION, -2*PIVOT_X-BODY_EXTENSION)]


def side_hardware():
    screws = []
    for x in mounts():
        for z in SCREW_Z:
            shaft = axis_y(1.47, 8, x, SEAT_Y+4, z)
            head = axis_y(2.7, 1.6, x, SEAT_Y-.8, z)
            drive = axis_y(1.22, .6, x, SEAT_Y-1.45, z, sides=6)
            screws.append(shaft + head - drive)
    return "Four M3 × 8 side cover screws", united(screws), METAL


def shell_geometry():
    outer = side_loft(SKIN_STATIONS)
    interior = side_loft(SKIN_STATIONS, inset=WALL)
    slots = [
        box(-57, -87, 27.5, 44, 22, 5),
        box(-10, -87, 27.5, 44, 22, 5),
    ]
    screw_positions = [(x, z) for x in mounts() for z in SCREW_Z]
    seats = [axis_y(3.7, .7, x, -91.76, z) for x, z in screw_positions]
    access = [axis_y(1.75, 24, x, -90, z) for x, z in screw_positions]
    arches = []
    for x in (96.0, -125.9):
        arch = profile(((x, -20), (x+1.5, 12), (x+8, 23), (x+15, 27),
                        (x+30, 27), (x+38, 21), (x+40, -20)))
        arches.append(arch.extrude(56).rotate((90, 0, 0)).translate((0, -49, 0)))
    return (outer - interior + united(seats)) - united(slots + access + arches)


def side_panel():
    """Right-hand cover parts in assembled coordinates. Mirror them for the left."""
    shell = shell_geometry()
    front = shell ^ box(.18, -106, -18, 180, 70, 85)
    rear = shell ^ box(-181, -106, -18, 180.82, 70, 85)
    return [
        ("Right front side cover", front, SIDE_COLOR),
        ("Right rear side cover", rear, SIDE_COLOR),
        side_hardware(),
    ]
