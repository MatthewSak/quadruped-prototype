"""Faceted structural chassis and lower cradle, dimensions in millimetres."""

import manifold3d as mf
from dimensions import BODY_END, BODY_SIDE, CAMERA_SHIFT, HIP_X


GRAPHITE = "#324650"


def profile(points):
    return mf.CrossSection([points], mf.FillRule.EvenOdd).hull()


def box(x, y, z, length, width, height):
    return mf.Manifold.cube((length, width, height)).translate((x, y, z))


def united(shapes):
    return mf.Manifold.batch_boolean(shapes, mf.OpType.Add)


def vertical_hole(x, y, z=0, depth=40, diameter=3.4):
    return mf.Manifold.cylinder(depth, diameter / 2, circular_segments=28).translate((x, y, z))


def rail_face(section, y, thickness):
    return section.extrude(thickness).rotate((90, 0, 0)).translate((0, y, 0))


def side_vent_cuts():
    cutters = []
    end = mf.CrossSection.circle(1.65, circular_segments=24)
    slot = mf.CrossSection.batch_hull([end.translate((-2, -3.4)), end.translate((2, 3.4))])
    bevel = slot.offset(.55, circular_segments=24)
    for center in (-27.5, 27.5):
        for offset in (-17.5, -10.5, -3.5, 3.5, 10.5, 17.5):
            opening = slot.translate((center+offset, 25.25))
            mouth = bevel.translate((center+offset, 25.25))
            through = rail_face(opening, BODY_SIDE+.4, 12)
            edge = mf.Manifold.batch_hull([rail_face(opening, BODY_SIDE-.55, .05),
                                          rail_face(mouth, BODY_SIDE+.02, .04)])
            cutters.append(through+edge)
    return cutters


def inner_relief(x0, x1, floor, ceiling, back=52):
    # The pocket roof slopes down into the wall so it closes without a shelf.
    section = profile(((46, floor), (back-1.2, floor), (back, floor+1.2),
                       (back, ceiling-6), (46, ceiling)))
    return section.extrude(x1-x0).transform(((0, 0, 1, x0), (1, 0, 0, 0), (0, 1, 0, 0)))


def pi_mount(x):
    section = profile(((35, 34), (44, 25), (48.6, 25), (48.6, 36), (35, 36)))
    return section.extrude(14).transform(((0, 0, 1, x-7), (1, 0, 0, 0), (0, 1, 0, 0)))


def side_rail():
    # Each flank carries both hip mounts. The near-full-depth sections
    # around them lead into long shear webs, with only local openings.
    full_section = profile(((-BODY_END, 8), (-147, 0), (124, 0), (145, 8),
                            (150, 19), (132, 28), (75, 42), (45, 47),
                            (-56, 47), (-122, 38), (-BODY_END, 22)))
    outer_section = profile(((-153, 9), (-143, 4), (119, 4), (140, 11),
                             (144, 18), (127, 25), (71, 39), (45, 43),
                             (-55, 43), (-117, 35), (-153, 22)))

    rail = mf.Manifold.batch_hull([rail_face(full_section, 50.5, 3.5),
                                   rail_face(outer_section, BODY_SIDE, 0.3)])

    pockets = [inner_relief(*span) for span in (
        (-144, -117, 8, 32), (-51, -4, 8, 42, 53.7),
        (4, 51, 8, 42, 53.7), (114, 127, 9, 27),
    )]
    rail -= united(pockets+side_vent_cuts())
    rail = united([rail, *[pi_mount(x) for x in (-58, 58)]])
    drill = [vertical_hole(x, 39, 24, 15) for x in (-58, 58)]
    drill += [mf.Manifold.cylinder(12, 1.7, circular_segments=28).rotate((90, 0, 0))
              .translate((x+offset, 58, 12)) for x in (-HIP_X, HIP_X) for offset in (-9,9)]
    return rail - united(drill)


def lower_frame():
    battery_points = [(x, y) for x in (-62, 62) for y in (-29, 29)]
    rear_shelf_points = [(x, y) for x in (-103, -79) for y in (-30, 30)]
    mount_points = battery_points + rear_shelf_points
    pads = [box(x - 6, y - 5, 0, 12, 10, 4) for x, y in mount_points]
    # Two longitudinal edge bars and three cross ties make an open floor.
    beams = [box(-111, y - 3.5, 0, 184, 7, 4) for y in (-29, 29)]
    beams += [box(x - 5, -48.5, 0, 10, 97, 4) for x in (-103, -62, 62)]
    frame = united(beams + pads)
    return frame - united([vertical_hole(x, y, -1, 7) for x, y in mount_points])


def diagonal_strut(x, y, width):
    # Prism with an inclined inner face to support the elevated front deck.
    outline = profile(((0, 0), (17, 0), (10, 18), (0, 18)))
    return outline.extrude(width).rotate((90, 0, 0)).translate((x, y + width / 2, 0))


def prow():
    outline = profile(((57, 35), (92, 48), (122, 49), (147, 33), (BODY_END, 19),
                       (BODY_END, -19), (147, -33), (122, -49), (92, -48), (57, -35)))
    # Window exposes the cable exit and leaves both electronics tabs and
    # the camera bridge attached to the frame at the outer sides.
    electronics_opening = profile(((55, -26), (72, -26), (93, -9), (93, 9), (72, 26), (55, 26)))
    center_opening = profile(((98, -10), (108, -24), (116, -26), (125, -15),
                              (125, 15), (116, 26), (108, 24), (98, 10)))
    nose_opening = profile(((147, -11), (153, -7), (154, 0), (153, 7),
                            (147, 11), (143.5, 6), (143.5, -6)))
    deck = (outline - electronics_opening - center_opening - nose_opening).extrude(4).translate((0, 0, 16))
    struts = [diagonal_strut(58, y, 8) for y in (-38, 38)]
    body = united([deck, *struts])
    drill = [vertical_hole(107+CAMERA_SHIFT, y, 15, 7) for y in (-13, 13)]
    drill += [vertical_hole(x, y, 15, 7) for x in (64, 94) for y in (-31, 31)]
    drill += [box(109.5+CAMERA_SHIFT, -4.5, 15, 7, 9, 6)]
    return body - united(drill)


def body_parts():
    """Return the new body solids in their assembled reference frame."""
    right = side_rail()
    chassis = united([right, right.mirror((0, 1, 0)), lower_frame(), prow()])
    mounting_clearance = [vertical_hole(62, y, -1, 8) for y in (-29, 29)]
    chassis -= united(mounting_clearance)
    return [("faceted structural chassis", chassis, GRAPHITE)]
