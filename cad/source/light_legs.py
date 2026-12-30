"""DM996 leg revision with reduced mid-span bulk and upright walking stance.

All horn/servo interfaces remain those of the measured-coupon revision.
Angles are geometric link angles, not calibrated servo commands.
"""
from functools import lru_cache
from math import cos, radians, sin

import manifold3d as mf

from body import united
from compact_shoulder import HIP_ORIGIN, ROLL_ORIGIN, shoulder_layout
from covered_roll import covered_saddle
from integrated_legs import THIGH_START, KNEE, SHIN_START, TOE, integrated_leg_layout
from legs import at_link
from long_chassis import DX, DY

THIGH_ANGLE = 118.0
SHIN_ANGLE = 74.0
INWARD_ROLL = 6.0
PRINTED_WEB_THICKNESS = 8.0


def rotate_about(solid, origin, angles):
    return solid.translate(tuple(-v for v in origin)).rotate(angles).translate(origin)


def _thin_midspan(start, ramp_start, ramp_end, end, original_top, new_top):
    """Relieve one face with long ramps; the broad original opposite face stays."""
    section = mf.CrossSection([[(start, original_top), (ramp_start, new_top),
                                (ramp_end, new_top), (end, original_top),
                                (end, 28), (start, 28)]])
    return section.extrude(80).rotate((90, 0, 0)).translate((0, 40, 0))


def _pocket(start, end, half_width, floor):
    width, length = 2*half_width, end-start
    radius = min(1.7, half_width/2)
    section = mf.CrossSection.square((length-2*radius, width-2*radius), center=True)
    section = section.offset(radius, circular_segments=24).translate(((start+end)/2, 0))
    return section.extrude(35-floor).translate((0, 0, floor))


@lru_cache(maxsize=3)
def lightweight_leg_layout(style='web'):
    shoulder = shoulder_layout()
    knee = integrated_leg_layout(thigh=shoulder['thigh'][1])
    upper, lower = knee['parts']['thigh'], knee['parts']['shin']
    if style == 'web':
        # Original full depths are17.2/15.6mm. Preserve8mm mid-span webs,
        # full proximal/distal joints, and7mm transitions rather than steps.
        thigh_cut = _thin_midspan(18, 25, 70, 77, 7.6, -1.6)
        shin_cut = _thin_midspan(45, 52, 97, 104, 7.7, .1)
    elif style == 'pockets':
        # Alternative for measured slicing comparison; not automatically used.
        thigh_cut = united([_pocket(25, 46, 6, -6.8), _pocket(49, 70, 6, -6.8)])
        shin_cut = united([_pocket(50, 70, 3.8, -5.1), _pocket(73, 97, 2.8, -5.1)])
    elif style == 'original':
        return shoulder, knee
    else:
        raise ValueError(style)
    upper -= at_link(thigh_cut, THIGH_START, KNEE)
    lower -= at_link(shin_cut, SHIN_START, TOE)
    result = dict(knee)
    result['parts'] = {'thigh': upper, 'shin': lower}
    return shoulder, result


def pose_part(solid, section, *, thigh=THIGH_ANGLE, shin=SHIN_ANGLE, roll=INWARD_ROLL):
    """Place a baseline right-front part; fixed, carrier, upper or lower motion."""
    _, knee = lightweight_leg_layout()
    hip_delta = thigh-118.0
    if section == 'lower':
        solid = rotate_about(solid, knee['origin'], (0, shin-26.0-hip_delta, 0))
    if section in ('upper', 'lower'):
        solid = rotate_about(solid, HIP_ORIGIN, (0, hip_delta, 0))
    if section != 'fixed':
        solid = rotate_about(solid, ROLL_ORIGIN, (roll, 0, 0))
    return solid.translate((DX, -DY, 0))


def front_leg_parts(style='web', **pose):
    shoulder, knee = lightweight_leg_layout(style)
    records = [
        ('Roll_saddle', covered_saddle(shoulder['roll_saddle'][1]), '#47677e', 'fixed'),
        ('Roll_carrier', shoulder['carrier'][1], '#344750', 'carrier'),
        ('Upper_leg', knee['parts']['thigh'], '#d3ddd6', 'upper'),
        ('Lower_leg', knee['parts']['shin'], '#394650', 'lower'),
        ('Foot', knee['foot'][1], '#27333D', 'lower'),
    ]
    return [(name, pose_part(solid, section, **pose), color) for name, solid, color, section in records]


def installed_leg_parts(style='web', **pose):
    output = []
    for name, solid, color in front_leg_parts(style, **pose):
        for label, rear, mirror in (
            ('Front_right', False, False), ('Front_left', False, True),
            ('Rear_right', True, False), ('Rear_left', True, True),
        ):
            placed = solid.mirror((1, 0, 0)) if rear else solid
            if mirror:
                placed = placed.mirror((0, 1, 0))
            output.append((f'{label}_{name}', placed, color))
    return output


def neutral_kinematics():
    a, b, r = map(radians, (THIGH_ANGLE, SHIN_ANGLE, INWARD_ROLL))
    height = 108*sin(a)+116*sin(b)
    below_roll = height+28
    lateral = -51.5*cos(r)+below_roll*sin(r)
    return {'upper_link_mm':108, 'lower_link_mm':116,
            'thigh_angle_deg':THIGH_ANGLE, 'shin_angle_deg':SHIN_ANGLE,
            'inward_roll_deg':INWARD_ROLL,
            'nominal_hip_to_ankle_x_mm':108*cos(a)+116*cos(b),
            'nominal_knee_vertical_force_lever_mm':116*cos(b),
            'nominal_roll_vertical_force_lever_mm':abs(lateral),
            'hip_to_ankle_vertical_mm':height*cos(r)+29.6*sin(r)}
