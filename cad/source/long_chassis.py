"""Longer chassis and hood with unchanged electronics mounting patterns."""

from body import lower_frame, prow, side_rail, united, vertical_hole
from dimensions import BODY_LENGTH, BODY_WIDTH
from print_chassis import split_chassis_parts
from print_hood import hood_print_parts


LENGTH_GAIN = 360 - BODY_LENGTH
WIDTH_GAIN = 128 - BODY_WIDTH
DX = LENGTH_GAIN / 2
DY = WIDTH_GAIN / 2
JOIN_OVERLAP = 0.025


def stretch_band(solid, axis, fixed_at, translated_at, increase, signs=(-1, 1)):
    """Stretch the overlap between a fixed inner region and a rigid outer region."""
    direction = tuple(int(i == axis) for i in range(3))
    stretch = 1 + increase / (translated_at - fixed_at)
    scale = tuple(stretch if i else 1 for i in direction)
    center = solid
    parts = []

    for sign in signs:
        outward = tuple(sign * i for i in direction)
        inward = tuple(-i for i in outward)
        if not center.is_empty():
            center = center.trim_by_plane(inward, -fixed_at - JOIN_OVERLAP)
        side = solid.trim_by_plane(outward, fixed_at - JOIN_OVERLAP)
        if side.is_empty():
            continue
        transition = side.trim_by_plane(inward, -translated_at - JOIN_OVERLAP)
        movable = side.trim_by_plane(outward, translated_at - JOIN_OVERLAP)
        if not transition.is_empty():
            offset = tuple(fixed_at * (1 - stretch) * i for i in outward)
            parts.append(transition.scale(scale).translate(offset))
        if not movable.is_empty():
            parts.append(movable.translate(tuple(increase * i for i in outward)))

    if not center.is_empty():
        parts.append(center)
    return united(parts)


def widen_flanks(solid):
    # Clear the Pi and splice mounting holes, then translate the rail as a unit.
    return stretch_band(solid, 1, 45.75, 46.45, DY)


def extended_chassis_parts():
    """Return the chassis halves and splice plates for the longer wheelbase."""
    rail = widen_flanks(stretch_band(side_rail(), 0, 67, 81, DX))
    base = widen_flanks(lower_frame())
    # Front control shelf holes stay fixed. Camera mount holes shift with the nose.
    nose = widen_flanks(stretch_band(prow(), 0, 103, 118, DX, signs=(1,)))
    chassis = united([rail, rail.mirror((0, 1, 0)), base, nose])
    chassis -= united([vertical_hole(62, y, -1, 8) for y in (-29, 29)])
    return split_chassis_parts(chassis, widen=widen_flanks)


def extended_hood_parts():
    """Expand the hood ends while preserving the four Pi-aligned mounting pins."""
    return [
        (name, stretch_band(stretch_band(solid, 0, 94, 118, DX), 1, 42, 47, DY), color)
        for name, solid, color in hood_print_parts()
    ]
