"""Removable ventilated hood for the Pi and both electronics racks."""

import manifold3d as mf
import numpy as np
from dimensions import BODY_END, BODY_HEIGHT, CAMERA_SHIFT


WALL = 1.2


def box(x, y, z, w, d, h):
    return mf.Manifold.cube((w,d,h)).translate((x-w/2,y-d/2,z))


def hull(*solids):
    return mf.Manifold.batch_hull(solids)


def shell_cavity(outer):
    """Offset each face inward, leaving the bottom open."""
    mesh = outer.to_mesh64()
    faces = mesh.vert_properties[mesh.tri_verts, :3]
    normals = np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0])
    normals /= np.linalg.norm(normals, axis=1)[:, None]
    offsets = np.einsum("ij,ij->i", normals, faces[:, 0])
    planes = np.unique(np.round(np.column_stack((normals, offsets)), 8), axis=0)
    cavity = box(0, 0, 40, 340, 110, 35)
    for plane in planes:
        normal = plane[:3]
        if normal[2] < -.999:
            continue
        cavity = cavity.trim_by_plane(-normal, WALL - plane[3])
    return cavity


def cover_parts():
    # The outer faces taper toward the front and tail. The tall center
    # clears the Pi case; the vented lower shoulders cover the stacked boards.
    outer = hull(box(-2,0,43,2*BODY_END-17,99,1), box(-1,0,57,2*BODY_END-34,101,1),
                 box(-5,0,71,111,91,1), box(-7,0,BODY_HEIGHT-1,95,77,1))
    # Keep the side edges above the chassis. A cut-off front face lets the
    # existing camera loom turn into the internal recess.
    front_notch = box(123+CAMERA_SHIFT,0,41,28,67,26)
    vents = [box(x,y,56,10,2.4,26) for x in (-42,-27,-12,3,18,33,48) for y in (-36,36)]
    vents += [box(x,0,57.5,37,8.5,18) for x in (-89,87)]
    # M3 access holes over the front and rear Pi sled pattern. Use only
    # the specified four through holes and spacers for the first fit test.
    pillars = [hull(mf.Manifold.cylinder(23,3.7,circular_segments=28).translate((x,y,43)),
                    box(x-13 if x>0 else x+13,y,69,5.6,5.6,6))
               for x in (-58,58) for y in (-39,39)]
    pins = [mf.Manifold.cylinder(38,1.8,circular_segments=28).translate((x,y,38))
            for x in (-58,58) for y in (-39,39)]
    # The chassis already closes the sides below the shoulder. Let the
    # mounting posts reach down there without duplicating the entire skirt.
    hood = (outer-shell_cavity(outer)).trim_by_plane((0,0,1), 49)
    hood = hood+(mf.Manifold.batch_boolean(pillars,mf.OpType.Add)^outer)
    rail_reliefs = [box(-4,y,41,174,12,6.5) for y in (-51.5,51.5)]
    hood -= mf.Manifold.batch_boolean(vents+pins+rail_reliefs+[front_notch],mf.OpType.Add)
    return [("Vented_electronics_hood",hood,"#a3afa3")]
