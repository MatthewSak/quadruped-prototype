"""Split the hood for a 230 × 150 × 140 mm print envelope."""

from math import atan2, degrees

import manifold3d as mf

from dimensions import BODY_END
from guard import cover_parts


SEAM_X = -52.0
SEAM_GAP = 0.24


def alignment_tab(y):
    # The tab meets the rear roof and extends under the front roof with 0.3 mm clearance.
    section = mf.CrossSection([[(-61.0, 70.45), (-49.1, 70.45), (-47.4, 71.0),
                                (-47.4, 71.9), (-53.4, 71.9), (-61.0, 71.7)]])
    return section.extrude(8).rotate((90, 0, 0)).translate((0, y + 4, 0))


def hood_print_parts():
    """Return the two hood sections in assembled coordinates, each with two M3 mounts."""
    _, hood, color = cover_parts()[0]
    rear = hood.trim_by_plane((-1, 0, 0), -SEAM_X + SEAM_GAP / 2)
    rear += alignment_tab(-25) + alignment_tab(25)
    front = hood.trim_by_plane((1, 0, 0), SEAM_X + SEAM_GAP / 2)
    return [("Vented_hood_rear", rear, color), ("Vented_hood_front", front, color)]


def orient_hood_for_print(name, solid):
    """Place the broad roof face on the bed, including the rear roof's slope."""
    if name == "Vented_hood_rear":
        rear_roof_angle = degrees(atan2(16, BODY_END - 70.5))
        solid = solid.rotate((180, -rear_roof_angle, 0))
    else:
        solid = solid.rotate((180, 0, 0))
    return solid.translate(tuple(-v for v in solid.bounding_box()[:3]))
