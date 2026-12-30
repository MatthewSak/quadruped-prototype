"""Two-piece chassis with removable internal splice plates for the Dreamer.

Coordinates match body.py. Fit the plates from inside before the battery sled.
Install four M3 × 10 socket-head screws and M3 hex nuts per plate.
"""

import manifold3d as mf

from body import GRAPHITE, body_parts, profile, united


SEAT_Z = 5.8
PLATE_TOP = 12.0
BOLT_Y = 42.3
BOLT_X = (-20, -9, 9, 20)


def chamfered_pad(x, y, length, width, corner, z, height):
    """Chamfer the plan corners without adding unsupported edges."""
    x0, x1 = x - length / 2, x + length / 2
    y0, y1 = y - width / 2, y + width / 2
    outline = profile(((x0 + corner, y0), (x1 - corner, y0),
                       (x1, y0 + corner), (x1, y1 - corner),
                       (x1 - corner, y1), (x0 + corner, y1),
                       (x0, y1 - corner), (x0, y0 + corner)))
    return outline.extrude(height).translate((0, 0, z))


def drill(x, z, height, radius, sides=32):
    return mf.Manifold.cylinder(height, radius, circular_segments=sides).translate((x, BOLT_Y, z))


def split_chassis_parts(chassis=None, *, widen=None):
    """Return print parts in their assembled positions, without hardware."""
    if chassis is None:
        _, chassis, _ = body_parts()[0]
    # The thin lower pad ties the original floor runner into the wall. The
    # raised socket starts beside the battery sled and sits below the vents.
    pad = chamfered_pad(0, 41.5, 59, 20, 3.0, 0, 4.0)
    seat = chamfered_pad(0, 43.1, 59, 17.4, 2.0, 3.9, 4.1)
    plate = chamfered_pad(0, 42.3, 52, 14.8, 2.0, SEAT_Z, PLATE_TOP - SEAT_Z)
    socket = chamfered_pad(0, 42.3, 52.5, 15.3, 2.0, SEAT_Z, PLATE_TOP - SEAT_Z + 1.0)
    # Screw heads recess into the underside. Standard 5.5 mm across-flat
    # nuts sit in slightly oversized hex pockets in the splice plates.
    shafts = united([drill(x, -1, 15, 1.7) for x in BOLT_X])
    counterbores = united([drill(x, -1, 4.2, 3.0) for x in BOLT_X])
    hex_pockets = united([drill(x, PLATE_TOP - 2.7, 4, 3.34, 6) for x in BOLT_X])
    plate = plate - shafts - hex_pockets
    reinforcement = pad + seat
    cuts = socket + shafts + counterbores
    if widen is not None:
        plate = widen(plate)
        reinforcement = widen(reinforcement)
        cuts = widen(cuts)
    mirror = (0, 1, 0)
    joined_chassis = chassis + reinforcement + reinforcement.mirror(mirror) - cuts - cuts.mirror(mirror)

    # A nominal butt seam leaves the original full-width shell envelope intact.
    rear = joined_chassis.trim_by_plane((-1, 0, 0), 0)
    front = joined_chassis.trim_by_plane((1, 0, 0), 0)
    return [
        ("Chassis_rear", rear, GRAPHITE),
        ("Chassis_front", front, GRAPHITE),
        ("Chassis_splice_left", plate, GRAPHITE),
        ("Chassis_splice_right", plate.mirror(mirror), GRAPHITE),
    ]
