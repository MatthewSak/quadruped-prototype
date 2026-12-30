"""Original quadruped leg concept, millimetres. Geometry is generated from parameters."""

from functools import lru_cache
from math import cos, radians, sin, sqrt

import manifold3d as mf
import numpy as np

from dimensions import BODY_SIDE, HIP_X


BRACKET = "#2F414C"
CRANK = "#344D5C"
THIGH = "#B86646"
SHIN = "#4C626E"
FOOT = "#27333D"
PIN = "#A5B1B4"
PIVOT_X = HIP_X
ROLL_Y = BODY_SIDE + 11
ROLL_Z = 12
PITCH_Y = 16
PITCH_Z = -28
THIGH_Y = 32.8
SHIN_LANE = 18.7
THIGH_LENGTH = 108
SHIN_LENGTH = 116


def section(points):
    return mf.CrossSection([points], mf.FillRule.EvenOdd)


def cylinder(radius, thickness, sides=32):
    return mf.Manifold.cylinder(thickness, radius, circular_segments=sides, center=True)


def centered_box(width, depth, height):
    return mf.Manifold.cube((width, depth, height), True)


def axis_y(radius, thickness, x, y, z, sides=32):
    return cylinder(radius, thickness, sides).rotate((90, 0, 0)).translate((x, y, z))


def axis_x(radius, thickness, x, y, z, sides=32):
    return cylinder(radius, thickness, sides).rotate((0, 90, 0)).translate((x, y, z))


def shoulder_bracket(x):
    plate_y = BODY_SIDE + 2.5
    back_plate = centered_box(38, 5, 24).translate((x, plate_y, 12))
    back_plate -= axis_y(1.7, 5.5, x-9, plate_y, 12) + axis_y(1.7, 5.5, x+9, plate_y, 12)
    back_plate -= centered_box(14.8, 5.5, 18.5).translate((x, plate_y, 9.1))
    ear_outline = section([(57.5, 0), (67, 0), (78, 7), (79, 17),
                           (69, 25), (57.5, 25)]).translate((BODY_SIDE - 54, 0))
    ear = ear_outline.extrude(6).transform(((0, 0, 1, -3), (1, 0, 0, 0), (0, 1, 0, 0)))
    ears = [ear.translate((x+offset, 0, 0))-axis_x(2.2, 6.4, x+offset, ROLL_Y, ROLL_Z)
            for offset in (-13, 13)]
    return back_plate + ears[0] + ears[1]


def pitch_carrier():
    # Its bent outline moves the leg around the bottom edge of the side rail.
    profile = section([(-7, -6), (-7, 5), (0, 8), (20.8, -4), (23.5, -13),
                       (22, -31), (17, -34), (10.1, -30), (11, -15), (6.5, -10)])
    eye = mf.CrossSection.circle(2.24, 32)
    shell = (profile-eye).extrude(14.0)
    shell = shell.transform(((0, 0, 1, -7), (1, 0, 0, 0), (0, 1, 0, 0)))
    return shell-axis_y(2.26, 19, 0, PITCH_Y, PITCH_Z)


def bezier_outline(start, segments, steps=12):
    point = np.array(start, dtype=float)
    outline = []
    for first, second, endpoint in segments:
        first, second, endpoint = np.array((first, second, endpoint), dtype=float)
        for t in np.arange(steps) / steps:
            u = 1 - t
            outline.append(u**3 * point + 3 * t * u**2 * first + 3 * t**2 * u * second + t**3 * endpoint)
        point = endpoint
    return np.array(outline)


def rounded_outline(outline, center, half_width):
    # Insets around the two faces round the shoulder without changing the plan profile.
    rings = ((-1, .90), (-.93, .95), (-.78, .984), (-.58, 1),
             (.58, 1), (.78, .984), (.93, .95), (1, .90))
    outline = np.ascontiguousarray(outline)
    center = np.asarray(center)
    vertices = []
    triangles = []
    count = len(outline)
    for layer, (height, scale) in enumerate(rings):
        points = center + (outline - center) * (1, scale)
        vertices.extend((x, y, half_width * height) for x, y in points)
        start = layer * count
        if layer == 0:
            triangles.extend((c, b, a) for a, b, c in mf.triangulate([points]))
            continue
        lower = start - count
        for j in range(count):
            nxt = (j + 1) % count
            triangles.extend(((lower+j, lower+nxt, start+nxt), (lower+j, start+nxt, start+j)))
        if layer == len(rings) - 1:
            triangles.extend((start+a, start+b, start+c) for a, b, c in mf.triangulate([points]))
    mesh = mf.Mesh(np.asarray(vertices, dtype=np.float32), np.asarray(triangles, dtype=np.uint32))
    return mf.Manifold(mesh)


def relieve_link(blank, cutting_profile):
    """Remove the top of the midsection while retaining a full bed-facing web."""
    cut = section(cutting_profile).extrude(64).rotate((90, 0, 0)).translate((0, 32, 0))
    return blank - cut


@lru_cache(maxsize=1)
def thigh_blank():
    length = THIGH_LENGTH
    # A proud cap at the hip flows into a curved shoulder and small knee eye.
    outline = bezier_outline((-13, -1), [
        ((-13, -13), (-6, -19), (8, -19)),
        ((26, -19), (33, -9), (54, -5)),
        ((75, -1), (84, -11), (length-1, -12)),
        ((length+7, -12.5), (length+13, -7), (length+13, 0)),
        ((length+13, 9), (length+7, 14), (length-4, 14)),
        ((77, 14), (61, 24), (37, 25)),
        ((14, 26), (-13, 17), (-13, -1)),
    ])
    blank = rounded_outline(outline, (length/2, 0), 7.5)
    blank = relieve_link(blank, [(17, 8), (33, .5), (78, .5), (94, 8),
                                 (94, 9), (17, 9)])
    return blank - cylinder(2.28, 19) - cylinder(2.28, 19).translate((length, 0, 0))


@lru_cache(maxsize=1)
def shin_blank():
    length = SHIN_LENGTH
    # The lower edge sweeps out from the joint and returns through a hooked ankle.
    outline = bezier_outline((-11, 0), [
        ((-11, -11), (-5, -14), (8, -13)),
        ((31, -11), (36, -1), (62, 4)),
        ((82, 8), (93, 4), (length-8, -7)),
        ((length+4, -16), (length+8, -7), (length+8, 0)),
        ((length+8, 8), (length+1, 10), (length-9, 13)),
        ((86, 24), (70, 27), (54, 23)),
        ((31, 17), (22, 13), (4, 14)),
        ((-7, 15), (-11, 9), (-11, 0)),
    ])
    window = bezier_outline((32, 8), [
        ((48, 10), (57, 12), (72, 12)),
        ((85, 12), (97, 7), (102, 8)),
        ((103, 10), (94, 14), (85, 17)),
        ((66, 22), (51, 17), (32, 10)),
        ((30.6, 9.5), (30.5, 8), (32, 8)),
    ], steps=8)
    blank = rounded_outline(outline, (length/2, 5), 6.5)
    blank = relieve_link(blank, [(14, 7), (28, .5), (93, .5), (107, 7),
                                 (107, 8), (14, 8)])
    return blank - section(window).extrude(18).translate((0, 0, -9)) - cylinder(2.28, 18)


@lru_cache(maxsize=1)
def foot_blank():
    # Rounded tread follows the ankle and leaves the shin's curved tip visible.
    tread = bezier_outline((-6, -8), [
        ((-6, -13), (0, -15), (6, -14)),
        ((11, -13), (14, -8), (14, -3)),
        ((14, 4), (10, 8), (4, 9)),
        ((-3, 9), (-7, 6), (-7, 1)),
        ((-7, -3), (-6, -5), (-6, -8)),
    ])
    solid = rounded_outline(tread, (3, -3), 10.5).translate((SHIN_LENGTH+2, -2, 0))
    shin = shin_blank()
    socket_clearance = shin + shin.translate((0, 0, -.12)) + shin.translate((0, 0, .12))
    return solid - socket_clearance


def at_link(solid, origin, end):
    ox, oy, oz = origin
    dx, dz = end[0]-ox, end[2]-oz
    length = sqrt(dx*dx+dz*dz)
    ax, az = dx/length, dz/length
    return solid.transform(((ax,-az,0,ox), (0,0,1,oy), (az,ax,0,oz)))


def pose_parts(fold_amount=0.0):
    """Return the assembly at a point along its free-space folding path."""
    fold = max(0.0, min(1.0, fold_amount))
    # Bring the long links close together before rolling them underneath.
    pitch_progress = min(1.0, 2 * fold)
    roll = -82 * max(0.0, 2 * fold - 1)
    base_thigh, base_shin = thigh_blank(), shin_blank()
    base_foot = foot_blank()

    def around_roll(solid, x):
        return solid.rotate((roll, 0, 0)).translate((x, ROLL_Y, ROLL_Z))

    output = []
    # The pairs nest with different knee positions once the shoulders turn in.
    for x_dir, end_label, tucked_thigh, tucked_shin in ((1, "front", 188, 10), (-1, "rear", 15, 190)):
        thigh_angle = radians(118 + (tucked_thigh - 118) * pitch_progress)
        shin_angle = radians(26 + (tucked_shin - 26) * pitch_progress)
        x = x_dir*PIVOT_X
        hip = (0, THIGH_Y, PITCH_Z)
        knee = (THIGH_LENGTH*cos(thigh_angle), THIGH_Y, PITCH_Z-THIGH_LENGTH*sin(thigh_angle))
        shin_top = (knee[0], knee[1]+SHIN_LANE, knee[2])
        toe = (shin_top[0]+SHIN_LENGTH*cos(shin_angle), shin_top[1], shin_top[2]-SHIN_LENGTH*sin(shin_angle))
        carrier = around_roll(pitch_carrier(),x)
        thigh = around_roll(at_link(base_thigh,hip,knee),x)
        shin = around_roll(at_link(base_shin,shin_top,toe),x)
        foot = around_roll(at_link(base_foot,shin_top,toe),x)
        knee_pin = around_roll(axis_y(2.15, SHIN_LANE+16, knee[0], knee[1]+SHIN_LANE/2,knee[2]),x)
        hip_pin = around_roll(axis_y(2.15, 33, 0, 24.7,PITCH_Z),x)
        roll_pin = axis_x(2.12,32.4,x,ROLL_Y,ROLL_Z)
        parts = (("clevis", shoulder_bracket(x), BRACKET), ("offset_carrier",carrier,CRANK),
                 ("thigh",thigh,THIGH), ("shin",shin,SHIN), ("foot",foot,FOOT),
                 ("roll_pin",roll_pin,PIN), ("hip_pin",hip_pin,PIN), ("knee_pin",knee_pin,PIN))
        for lateral_label in ("left","right"):
            for name,solid,color in parts:
                posed = solid if lateral_label=="left" else solid.mirror((0,1,0))
                output.append((f"{end_label}_{lateral_label}_{name}",posed,color))
    return output


def leg_parts(tucked=False):
    return pose_parts(1.0 if tucked else 0.0)
