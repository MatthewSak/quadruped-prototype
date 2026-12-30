"""Lightweight 360 x 128 mm body revision, in assembled coordinates.

This is a prototype load path, not a verified strength rating. Original servo,
splice, Pi, board-shelf, battery and hood fastener locations are retained. The
outside rail skin is 2.4 mm where pocketed; full-depth material remains at the
servo stations, Pi supports and chassis splice. Cosmetic covers are not used
as structural members. Existing M3 hardware and WAGO clips are reused.
"""

from functools import lru_cache

import manifold3d as mf

from body import box, united
from dimensions import BODY_END, BODY_HEIGHT, CAMERA_SHIFT
from electronics import electronics_parts
from flush_shoulder import SIDE_COLOR, SKIN_STATIONS, mounts, shell_geometry, side_loft
from guard import box as hood_box, hull, shell_cavity
from long_chassis import DX, DY, extended_chassis_parts, stretch_band
from legs import PIVOT_X, axis_y


RAIL_SKIN = 2.4
HOOD_WALL = 1.2  # The existing thin hood wall is preserved.
HOOD_SEAM = 0.0
HOOD_GAP = 0.30
HIP_FLOOR_RELIEF_TOP = 2.2
HIP_FLOOR_CLEARANCE = 1.0


def _rounded_window(x0, x1, z0, z1, y=48.0, depth=22.0, radius=3.0):
    """Rounded through-window in a side rail, leaving smooth stress transitions."""
    width, height = x1-x0, z1-z0
    section = mf.CrossSection.square((width-2*radius, height-2*radius), center=True)
    section = section.offset(radius, circular_segments=32).translate(((x0+x1)/2, (z0+z1)/2))
    return section.extrude(depth).rotate((90, 0, 0)).translate((0, y+depth, 0))


@lru_cache(maxsize=1)
def _hip_floor_reliefs():
    """Local underside relief for the hip cases through4-8deg inward roll.

    The AABB envelope includes ears/labels plus1mm allowance. Only the lower
    2.2mm of the original6mm rail chord can be removed, leaving at least
    3.8mm above the relief. M3 rail bolt centres remain atZ12mm. Imports are
    local so the leg module does not become a top-level body dependency.
    """
    from dm996_visual import servo_case_parts
    from light_legs import lightweight_leg_layout, pose_part

    shoulder, _ = lightweight_leg_layout()
    base_case = united([shoulder['hip']['place'](solid)
                        for _, solid, _ in servo_case_parts()])
    front = []
    for roll in (4.0, 6.0, 8.0):
        placed = pose_part(base_case, 'carrier', roll=roll)
        x0, y0, z0, x1, y1, z1 = placed.bounding_box()
        allowance = HIP_FLOOR_CLEARANCE
        top = min(z1+allowance, HIP_FLOOR_RELIEF_TOP)
        front.append(box(x0-allowance, y0-allowance, z0-allowance,
                         x1-x0+2*allowance, y1-y0+2*allowance,
                         top-z0+allowance))
    front = united(front)
    return united([front, front.mirror((0, 1, 0)),
                   front.mirror((1, 0, 0)),
                   front.mirror((1, 0, 0)).mirror((0, 1, 0))])


@lru_cache(maxsize=1)
def lightweight_chassis_parts():
    """Chassis halves/splices; original bolt seats and load-entry blocks remain."""
    original = extended_chassis_parts()

    # Inner pocket opens toward the electronics bay, leaving an outer 2.4 mm
    # side skin and the existing 6 mm bottom / 4 mm upper chords. Deep blocks
    # around +/-110.9 mm remain solid for the shoulder rail bolts.
    inward_pockets = []
    outer_y = 64.0
    cutter = box(-173, 48.0, 6.0, 354, outer_y-RAIL_SKIN-48.0, 35.0)
    # Full-depth shoulder blocks tie each pair of rail bolts to the bottom
    # chord. Short transverse ribs brace the channel at the Pi / seam nodes.
    keeps = [box(x-17, 48, 0, 34, 20, 24) for x in (-PIVOT_X-DX, PIVOT_X+DX)]
    keeps += [box(x-6, 34, 6, 12, 35, 35) for x in (-58, 58)]
    keeps += [box(-32, 34, 0, 64, 35, 13)]
    cutter -= united(keeps)
    inward_pockets.append(cutter)

    # Through-windows retain longitudinal chords and short full-height webs.
    # The centre cut sits above, and clear of, the bolted splice plates.
    windows = [
        _rounded_window(-25, 25, 17, 39),
        _rounded_window(-83, -69, 8, 36, radius=2.4),
        _rounded_window(-47, -34, 8, 38, radius=2.4),
        _rounded_window(34, 47, 8, 38, radius=2.4),
        _rounded_window(69, 83, 8, 36, radius=2.4),
        _rounded_window(-169, -141, 9, 27),
        _rounded_window(141, 160, 10, 27),
    ]
    right_cuts = united(inward_pockets + windows)
    all_cuts = right_cuts + right_cuts.mirror((0, 1, 0)) + _hip_floor_reliefs()
    result = []
    for name, solid, color in original:
        # Splice plates retain their original full fastener engagement.
        modified = solid-all_cuts if name.startswith('Chassis_') and 'splice' not in name else solid
        result.append((name, modified, color))
    return result


def _base_hood():
    """Original faceted skin with small tubular posts instead of filled wedges."""
    outer = hull(
        hood_box(-2, 0, 43, 2*BODY_END-17, 99, 1),
        hood_box(-1, 0, 57, 2*BODY_END-34, 101, 1),
        hood_box(-5, 0, 71, 111, 91, 1),
        hood_box(-7, 0, BODY_HEIGHT-1, 95, 77, 1),
    )
    shell = (outer-shell_cavity(outer)).trim_by_plane((0, 0, 1), 49)
    posts = []
    holes = []
    for x in (-58, 58):
        for y in (-39, 39):
            # 2.4 mm radial wall preserves the existing M3 access bore.
            post = mf.Manifold.cylinder(32, 4.2, circular_segments=32).translate((x, y, 43))
            hole = mf.Manifold.cylinder(40, 1.8, circular_segments=32).translate((x, y, 38))
            posts.append(post ^ outer)
            holes.append(hole)
    shell += united(posts)
    holes += [hood_box(x, y, 56, 10, 2.4, 26)
              for x in (-42, -27, -12, 3, 18, 33, 48) for y in (-36, 36)]
    holes += [hood_box(x, 0, 57.5, 37, 8.5, 18) for x in (-89, 87)]
    holes += [hood_box(-4, y, 41, 174, 12, 6.5) for y in (-51.5, 51.5)]
    holes += [hood_box(123+CAMERA_SHIFT, 0, 41, 28, 67, 26)]
    return shell-united(holes)


@lru_cache(maxsize=1)
def lightweight_hood_parts():
    """Two balanced hood panels, each under 180 mm in X, with four old mounts."""
    hood = stretch_band(stretch_band(_base_hood(), 0, 94, 118, DX), 1, 42, 47, DY)
    rear = hood.trim_by_plane((-1, 0, 0), -HOOD_SEAM+HOOD_GAP/2)
    front = hood.trim_by_plane((1, 0, 0), HOOD_SEAM+HOOD_GAP/2)

    # Rear-owned alignment tongues slide below the front roof. The rear step
    # intersects its roof by 0.35 mm; the free end has 0.25 mm roof clearance.
    tab_section = mf.CrossSection([[(-8, 70.1), (7, 70.1), (7, 72.55),
                                    (-.2, 72.55), (-.2, 73.15), (-8, 73.15)]])
    for y in (-25, 25):
        tab = tab_section.extrude(8).rotate((90, 0, 0)).translate((0, y+4, 0))
        rear += tab
    return [('Vented_hood_rear', rear, '#d3ddd6'),
            ('Vented_hood_front', front, '#d3ddd6')]


@lru_cache(maxsize=1)
def lightweight_side_panels():
    """Four short servo covers, reusing all eight original M3 side screws.

    The redundant full-length cosmetic skirt is removed. The chassis side
    rail and upper hood still bound the centre electronics bay. These panels
    cover the roll cases and retain the existing two screw seats per cover.
    """
    # Covers carry no limb load: three 0.4 mm extrusion lines are sufficient
    # for the prototype cosmetic skin. The original thicker screw seats stay.
    thin_skin = side_loft(SKIN_STATIONS)-side_loft(SKIN_STATIONS, inset=1.2)
    seats = united([axis_y(5.0, 7, x, -91, z)
                    for x in mounts() for z in (5.5, 37.5)])
    shell = shell_geometry() ^ (thin_skin+seats)
    # Rear legs oppose the front legs: mirror the complete front cover about
    # X=0 rather than using the old same-direction rear case at -145.28 mm.
    # This also mirrors the original front screw seats to +/-76.58 mm.
    front = shell ^ box(47, -106, -18, 59, 70, 85)
    right = [
        ('Right front side cover', front, SIDE_COLOR),
        ('Right rear side cover', front.mirror((1, 0, 0)), SIDE_COLOR),
    ]
    result = []
    for name, solid, color in right:
        result.append((name, solid, color))
        result.append((name.replace('Right', 'Left'), solid.mirror((0, 1, 0)), color))
    return result


@lru_cache(maxsize=1)
def lightweight_electronics_parts():
    """Lighter tray floors; full pads, zip-tie guides and WAGO springs retained."""
    result = []
    for name, solid, color in electronics_parts():
        x0, y0, z0, x1, y1, z1 = solid.bounding_box()
        # Existing tray floors are 2.6-3.0 mm. Remove only 0.4 mm below broad
        # unloaded spans; leave 3 mm annular pads at every original M3 hole.
        cuts = box(x0-1, y0-1, z0-.1, x1-x0+2, y1-y0+2, .5)
        if name == 'Battery_sled':
            points = [(x, y) for x in (-62, 62) for y in (-29, 29)]
        elif name == 'Pi_case_sled':
            points = [(x, y) for x in (-58, 58) for y in (-39, 39)]
        elif name.startswith('Front_control'):
            points = [(x, y) for x in (64, 94) for y in (-31, 31)]
        else:
            points = [(x, y) for x in (-103, -79) for y in (-30, 30)]
        preserve = [box(x-6, y-6, z0-1, 12, 12, 5) for x, y in points]
        if name == 'WAGO_5V_shelf':
            # Entire clip roots/floors and the moulded +/- labels are kept.
            preserve += [box(-106, y-11.5, z0-1, 27, 23, 18) for y in (-12.5, 12.5)]
        cuts -= united(preserve)
        result.append((name, solid-cuts, color))
    return result


def lightweight_body_parts():
    """All body print geometry, with each installed copy listed once."""
    return (lightweight_chassis_parts() + lightweight_hood_parts()
            + lightweight_side_panels() + lightweight_electronics_parts())


if __name__ == '__main__':
    for name, solid, _ in lightweight_body_parts():
        bounds = solid.bounding_box()
        dims = [round(bounds[i+3]-bounds[i], 2) for i in range(3)]
        print(name, 'cm3', round(solid.volume()/1000, 2), 'bounds', dims,
              'components', len(solid.decompose()), 'status', solid.status(), flush=True)
