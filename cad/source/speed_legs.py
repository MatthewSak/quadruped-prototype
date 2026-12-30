"""Rev G DM996 legs: open curved midspans with untouched joint interfaces.

The two 108/116 mm links, baseline pivots, stock-horn seats, M1.4 bearing
faces, servo cradles, M3 ear fasteners, ankle sockets and cable exit remain
at their Rev F coordinates. Only material inside the link midspans is
removed. This is a printable prototype load path, not a strength rating.
"""
from functools import lru_cache

import manifold3d as mf

from body import box, united
from covered_roll import covered_saddle
from integrated_legs import THIGH_START, KNEE, SHIN_START, TOE
from legs import at_link
from light_legs import (
    THIGH_ANGLE, SHIN_ANGLE, INWARD_ROLL, lightweight_leg_layout,
    neutral_kinematics as _neutral_kinematics, pose_part,
)


MIDSPAN_DEPTH_MM = 6.0


def _rounded_slot(x0, x1, center_y, half_width):
    """One rounded through-window, in a link's flat local XY frame."""
    r = min(half_width, (x1-x0)/2)
    # A capsule whose straight sides run along the link; fillets keep the
    # remaining longitudinal ribs from ending in sharp internal corners.
    ends = [mf.Manifold.cylinder(60, r, circular_segments=40).translate((x, center_y, -30))
            for x in (x0+r, x1-r)]
    return mf.Manifold.batch_hull(ends)


def _tapered_window(x0, x1, y0, y1, radius0, radius1):
    """Rounded window follows the shin's narrowing curved ankle neck."""
    ends = [mf.Manifold.cylinder(60, r, circular_segments=40).translate((x, y, -30))
            for x, y, r in ((x0+radius0, y0, radius0),
                            (x1-radius1, y1, radius1))]
    return mf.Manifold.batch_hull(ends)


def _ramped_face_relief(start, full_start, full_end, end, old_top, new_top):
    """Shallow open relief; full joint ends and transition ramps remain."""
    section = mf.CrossSection([[(start, old_top), (full_start, new_top),
                               (full_end, new_top), (end, old_top),
                               (end, 30), (start, 30)]])
    return section.extrude(70).rotate((90, 0, 0)).translate((0, 35, 0))


@lru_cache(maxsize=1)
def speed_leg_layout():
    """Publish lighter leg solids with the same interface as Rev F."""
    source_shoulder, source_knee = lightweight_leg_layout()
    shoulder, knee = dict(source_shoulder), dict(source_knee)
    upper = source_knee['parts']['thigh']
    lower = source_knee['parts']['shin']

    # Retain full material for 23 mm at the upper hip, 26 mm at the knee,
    # and a 7 mm transverse bridge between the two rounded upper windows.
    # Minimum midspan outline ribs are approximately 4 mm wide; a 6 mm
    # out-of-plane web ties those ribs to the unchanged joint blocks.
    upper_cuts = united([
        _rounded_slot(24, 48, .8, 6.2),
        _rounded_slot(55, 80, .8, 5.9),
        _ramped_face_relief(19, 26, 71, 78, -1.6, -3.6),
    ])
    upper -= at_link(upper_cuts, THIGH_START, KNEE)

    # The shin window begins beyond the servo cradle and its ear pads.
    # Leave a full cross bridge at 72--78 mm and an unmodified 12+ mm
    # ankle end, so its existing fitted foot is still interchangeable.
    lower_cuts = united([
        _tapered_window(49, 71, 2.1, 2.6, 5.7, 4.7),
        _tapered_window(78, 101, 2.0, 1.2, 4.0, 2.9),
        _ramped_face_relief(46, 53, 96, 103, .1, -1.9),
    ])
    lower -= at_link(lower_cuts, SHIN_START, TOE)

    knee['parts'] = {'thigh': upper, 'shin': lower}
    # The original socket/servo/horn interfaces are deliberately reused.
    # Foot and carrier material is not removed near fit-critical geometry.
    return shoulder, knee


def front_leg_parts(**pose):
    shoulder, knee = speed_leg_layout()
    records = [
        ('Roll_saddle', covered_saddle(shoulder['roll_saddle'][1]), '#47677e', 'fixed'),
        ('Roll_carrier', shoulder['carrier'][1], '#344750', 'carrier'),
        ('Upper_leg', knee['parts']['thigh'], '#d3ddd6', 'upper'),
        ('Lower_leg', knee['parts']['shin'], '#394650', 'lower'),
        ('Foot', knee['foot'][1], '#27333D', 'lower'),
    ]
    return [(name, pose_part(solid, section, **pose), color)
            for name, solid, color, section in records]


def installed_leg_parts(**pose):
    output = []
    for name, solid, color in front_leg_parts(**pose):
        for label, rear, left in (
            ('Front_right', False, False), ('Front_left', False, True),
            ('Rear_right', True, False), ('Rear_left', True, True),
        ):
            placed = solid.mirror((1, 0, 0)) if rear else solid
            if left:
                placed = placed.mirror((0, 1, 0))
            output.append((f'{label}_{name}', placed, color))
    return output


def neutral_kinematics():
    result = _neutral_kinematics()
    result.update({'revision': 'Rev G open-rib midspans',
                   'midspan_depth_mm': MIDSPAN_DEPTH_MM,
                   'joint_centres_changed': False,
                   'horn_pair_spacing_mm': 15.0})
    return result


if __name__ == '__main__':
    _, old = lightweight_leg_layout()
    shoulder, knee = speed_leg_layout()
    for label, key in (('Upper_leg', 'thigh'), ('Lower_leg', 'shin')):
        solid = knee['parts'][key]
        print(label, 'cm3', round(solid.volume()/1000, 4),
              'saved_cm3', round((old['parts'][key]-solid).volume()/1000, 4),
              'status', solid.status(), 'components', len(solid.decompose()), flush=True)
