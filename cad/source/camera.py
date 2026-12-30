"""Removable camera mount for the original chassis, dimensions in millimetres."""

import manifold3d as mf
from dimensions import CAMERA_SHIFT


def box(x, y, z, width, depth, height):
    return mf.Manifold.cube((width, depth, height)).translate((x-width/2,y-depth/2,z))


def hull(*items):
    return mf.Manifold.batch_hull(items)


def camera_parts():
    # A shallow carrier slides forward of the frame. The webcam can grip
    # the 6 mm upper edge, and two openings take its restraint strap.
    base = hull(box(105,0,20,5,36,4),box(127,0,20,7,54,4))
    upright = hull(box(128,0,23,6,54,4),box(128,0,45,6,40,4))
    gussets = [hull(box(113,y,20,8,5,3),box(126,y,20,5,5,20)) for y in (-17,17)]
    cuts = [mf.Manifold.cylinder(7,1.7,circular_segments=32).translate((107,y,19)) for y in (-13,13)]
    cuts += [box(129,y,31,9,4,10) for y in (-12,12)]
    cable_guide = box(113,0,19,7,12,7)
    mount = mf.Manifold.batch_boolean([base,upright,*gussets],mf.OpType.Add)
    mount -= mf.Manifold.batch_boolean(cuts+[cable_guide],mf.OpType.Add)
    return [("Camera_carrier", mount.translate((CAMERA_SHIFT,0,0)),"#34454f")]


def camera_proxy():
    """Simplified USB camera envelope for the render only."""
    housing = hull(box(129,0,49,15,60,12),box(129,0,51,20,65,18))
    lens = mf.Manifold.cylinder(2.5,5.2,circular_segments=36).rotate((0,90,0)).translate((139,0,60))
    return [("USB_camera_envelope",housing.translate((CAMERA_SHIFT,0,0)),"#202a2c"),
            ("Lens",lens.translate((CAMERA_SHIFT,0,0)),"#497b82")]
