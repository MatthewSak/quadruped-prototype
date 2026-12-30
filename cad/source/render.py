"""Render orthographic previews of the exact solids used in the STL exports."""

from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from export import OUT, assembly
from camera import camera_proxy
from electronics import battery_sled, hardware_proxies, TRAY
from dimensions import BODY_LENGTH, BODY_WIDTH, BODY_HEIGHT


def render(vent_detail=False, cradle_detail=False):
    parts = assembly()
    floor_shift = next(s.bounding_box()[2]-20 for n,s,_ in parts if n == "Camera_carrier")
    parts += [(n, s.translate((0, 0, floor_shift)), c)
              for n,s,c in camera_proxy() + hardware_proxies()]
    height = max(s.bounding_box()[5] for _,s,_ in parts)
    target = np.array((5, 0, height/2 - 10))
    direction = np.array((335, -615, 235), dtype=float)
    scale = max(176, height*.68)
    if vent_detail:
        target = np.array((0, -56, floor_shift+25))
        direction = np.array((65, -640, 56), dtype=float)
        scale = 52
    if cradle_detail:
        parts = [("Battery_sled", battery_sled(), TRAY)]
        target = np.array((0, 5.5, 7))
        direction = np.array((0, -250, 570), dtype=float)
        scale = 72
    direction /= np.linalg.norm(direction)
    right = np.cross((0, 0, 1), direction)
    right /= np.linalg.norm(right)
    up = np.cross(direction, right)
    camera_frame = np.stack((right, -up, direction)).T

    width, height = 1100, 750
    pixel_scale = height / (2 * scale)
    canvas = np.full((height,width,3), (237, 241, 240), dtype=np.uint8)
    depth = np.full((height,width), -np.inf, dtype=np.float32)
    sun = np.array((-.35, -.65, .68))
    fill = np.array((.72, -.60, .35))
    for _, solid, color in parts:
        mesh = solid.to_mesh()
        vertices = np.asarray(mesh.vert_properties[:, :3], dtype=float)
        triangles = vertices[mesh.tri_verts]
        normal = np.cross(triangles[:,1]-triangles[:,0], triangles[:,2]-triangles[:,0])
        front = (normal @ direction) > 1e-8
        normal = normal[front]
        normal /= np.linalg.norm(normal, axis=1)[:,None]
        image_triangles = ((vertices-target) @ camera_frame)[mesh.tri_verts[front]]
        image_triangles[:,:,:2] = image_triangles[:,:,:2] * pixel_scale + (width/2,height/2)
        intensity = .52 + .45*np.maximum(0, normal @ sun) + .22*np.maximum(0, normal @ fill)
        base = np.array([int(color[i:i+2], 16) for i in (1, 3, 5)])
        finishes = np.clip(intensity[:,None]*base, 0, 255).astype(np.uint8)
        for patch, finish in zip(image_triangles, finishes):
            rasterize(patch, finish, canvas, depth)
    return Image.fromarray(canvas)


def rasterize(points, color, canvas, depth):
    height, width = depth.shape
    x0, y0 = np.maximum(0, np.floor(points.min(axis=0)[:2]).astype(int))
    x1, y1 = np.minimum((width, height), np.ceil(points.max(axis=0)[:2]).astype(int)+1)
    if x1 <= x0 or y1 <= y0:
        return
    a, b, c = points
    ba, ca = b-a, c-a
    determinant = ba[0]*ca[1] - ba[1]*ca[0]
    if abs(determinant) < 1e-8:
        return
    x = np.arange(x0, x1)[None,:] + .5 - a[0]
    y = np.arange(y0, y1)[:,None] + .5 - a[1]
    u = (x*ca[1] - y*ca[0]) / determinant
    v = (y*ba[0] - x*ba[1]) / determinant
    z = a[2] + u*ba[2] + v*ca[2]
    tile = depth[y0:y1,x0:x1]
    visible = (u >= -1e-8) & (v >= -1e-8) & (u+v <= 1+1e-8) & (z > tile)
    tile[visible] = z[visible]
    canvas[y0:y1,x0:x1][visible] = color


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    canvas = Image.new("RGB", (1780,810), "#f5f7f6")
    draw = ImageDraw.Draw(canvas)
    fonts = Path("/System/Library/Fonts/Supplemental")

    def text(x,y,label,size,bold=False,fill="#1e3639"):
        font = ImageFont.truetype(str(fonts/("Arial Bold.ttf" if bold else "Arial.ttf")),size)
        draw.text((x,y),label,fill=fill,font=font,anchor="lt")

    def panel(view, x, y, width, height):
        view = view.resize((width,height),Image.Resampling.LANCZOS)
        mask = Image.new("L",view.size)
        ImageDraw.Draw(mask).rounded_rectangle((0,0,width-1,height-1),20,fill=255)
        canvas.paste(view,(x,y),mask)

    text(47,36,"Custom quadruped",49,True)
    text(49,104,f"Lighter print revision  ·  {BODY_LENGTH:.1f} × {BODY_WIDTH:.0f} × {BODY_HEIGHT:.0f} mm body",25,fill="#4b6164")
    panel(render(), 45, 158, 890, 607)
    panel(render(vent_detail=True).crop((0, 190, 1100, 640)), 975, 158, 760, 311)
    panel(render(cradle_detail=True).crop((0, 160, 1100, 587)), 975, 485, 760, 295)
    text(72,185,"Standing",28,True)
    text(1002,185,"Side grille",28,True,fill="#edf1f0")
    text(1002,511,"Battery cradle with zip tie slots",28,True)
    canvas.save(OUT/"Original_robot_preview.png", optimize=True)


if __name__ == "__main__":
    main()
