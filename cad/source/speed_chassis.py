"""Rev G open service-frame body for the existing DM996 prototype.

All coordinates and fastener interfaces remain those of Rev F. Material is
removed from unloaded tray spans and cosmetic panels, rather than from the
servo-mount, splice, or electronics bolt seats. The hood becomes an optional
open service guard: the cased Pi and wire racks stay accessible from above.
This is prototype geometry, not a structural or walking performance rating.
"""

from functools import lru_cache

import manifold3d as mf

from body import box, united, profile, rail_face, pi_mount, vertical_hole, lower_frame, prow
from dimensions import CAMERA_SHIFT, BODY_END, BODY_SIDE, HIP_X
from light_chassis import (
    _hip_floor_reliefs,
    lightweight_chassis_parts,
    lightweight_electronics_parts,
    lightweight_hood_parts,
    lightweight_side_panels,
)
from long_chassis import DX, extended_chassis_parts, stretch_band, widen_flanks
from legs import PIVOT_X
from print_chassis import split_chassis_parts


def rounded_xy(x, y, width, depth, z, height, radius=4):
    section = mf.CrossSection.square((width-2*radius, depth-2*radius), center=True)
    section = section.offset(radius, circular_segments=24)
    return section.extrude(height).translate((x, y, z))


def rail_window(x0, x1, z0, z1, radius=3):
    section = mf.CrossSection.square((x1-x0-2*radius, z1-z0-2*radius), center=True)
    section = section.offset(radius, circular_segments=24)
    return section.extrude(24).rotate((90, 0, 0)).translate(((x0+x1)/2, 72, (z0+z1)/2))


@lru_cache(maxsize=1)
def guarded_chassis_parts():
    """Deeper open webs, retained six-mm rail chord and full fastening nodes."""
    windows = [
        rail_window(-88, -66, 7, 40),
        rail_window(-50, -34, 7, 40),
        rail_window(34, 50, 7, 40),
        rail_window(66, 88, 7, 40),
        rail_window(-172, -138, 7, 30),
        rail_window(138, 160, 9, 27),
        rail_window(-26, 26, 15, 40),
    ]
    flank = united(windows)
    cuts = flank + flank.mirror((0, 1, 0))

    # Remove one millimetre beneath broad floor spans. Keep all battery/rack
    # pads, cross-tie roots, the central splice and the elevated nose struts.
    floor = box(-173, -48, -.1, 346, 96, 1.1)
    keep = [box(-32, -70, -1, 64, 140, 10)]
    keep += [box(x-7, -70, -1, 14, 140, 8) for x in (-103, -62, 62)]
    keep += [box(x-7, y-7, -1, 14, 14, 8)
             for x in (-103, -79, -62, 62) for y in (-30, 30)]
    keep += [box(x-18, -70, -1, 36, 140, 26)
             for x in (-PIVOT_X-DX, PIVOT_X+DX)]
    floor -= united(keep)
    cuts += floor

    # The nose floor retains its perimeter and all board/camera bolt seats;
    # these broad openings also expose the existing signal-cable path.
    nose_openings = [rounded_xy(132, y, 33, 16, 14.8, 7, 3) for y in (-26, 26)]
    cuts += united(nose_openings)

    result = []
    for name, solid, color in lightweight_chassis_parts():
        result.append((name, solid if 'splice' in name else solid-cuts, color))
    return result


def _xz_prism(section, depth=6.0, top_slope=False):
    """Place an X/Z section in the outside channel of the positive-Y rail."""
    slope=.4 if top_slope else 0
    offset=-4 if top_slope else 0
    return section.extrude(depth).transform(((1,0,0,0),(0,0,-1,64),(0,1,slope,offset)))


def _brace(start,end,radius=1.8):
    disk=mf.CrossSection.circle(radius,circular_segments=16)
    section=mf.CrossSection.batch_hull([disk.translate(start),disk.translate(end)])
    return _xz_prism(section)


def _rail_blank():
    """Original dimensional envelope without obsolete decorative vent slots."""
    full=profile(((-BODY_END,8),(-147,0),(124,0),(145,8),(150,19),
                  (132,28),(75,42),(45,47),(-56,47),(-122,38),(-BODY_END,22)))
    outer=profile(((-153,9),(-143,4),(119,4),(140,11),(144,18),
                   (127,25),(71,39),(45,43),(-55,43),(-117,35),(-153,22)))
    rail=mf.Manifold.batch_hull([rail_face(full,50.5,3.5),rail_face(outer,BODY_SIDE,.3)])
    rail += united([pi_mount(x) for x in (-58,58)])
    holes=[vertical_hole(x,39,24,15) for x in (-58,58)]
    holes += [mf.Manifold.cylinder(12,1.7,circular_segments=28).rotate((90,0,0))
              .translate((x+d,58,12)) for x in (-HIP_X,HIP_X) for d in (-9,9)]
    return widen_flanks(stretch_band(rail-united(holes),0,67,81,DX))


@lru_cache(maxsize=1)
def speed_chassis_parts():
    """Open C-channel trusses between retained full-depth load nodes.

    Narrow 3.2/3.6 mm upper/lower chords carry the rail load. Four-mm-class
    diagonal webs close the open bays, and full original blocks remain at
    the shoulder bolts, chassis splice, Pi support and electronics seats.
    The construction is clipped by the original chassis envelope; it never
    extends into a new servo/electronics clearance volume.
    """
    # The outer edge is four millimetres lower than the inner edge of the
    # original faceted rail; this shear follows that top surface exactly.
    top=[(-180,22),(-140.68445,38),(-56,47),(45,47),
         (93.68445,42),(150.68445,28),(168.68445,19)]
    strip=mf.CrossSection([top+[(x,z-3.2) for x,z in reversed(top)]],mf.FillRule.EvenOdd)
    flank=[_xz_prism(strip,top_slope=True),box(-180,58,0,360,6,3.6)]
    flank += [_brace(a,b) for a,b in (
        ((-170,20),(-126,12)),
        ((-94,12),(-66,40.7)),
        ((-50,10),(-32,41.4)),
        ((32,41.4),(50,10)),
        ((66,40.3),(94,12)),
        ((127,13),(159,18.5)),
    )]
    # Short vertical webs terminate the open bays at their mounting nodes.
    flank += [box(x-2,58,0,4,6,47) for x in (-58,58)]
    flank += [box(x-2,58,5.5,4,6,41) for x in (-PIVOT_X-DX,PIVOT_X+DX)]
    # Keep the minimum 3.8-mm rail floor remaining over the hip clearance
    # reliefs, rather than thinning those local loaded chords to 1.4 mm.
    flank += [box(x-29,54,0,58,10,6) for x in (-PIVOT_X-DX,PIVOT_X+DX)]
    railmask=united(flank)
    mask=railmask+railmask.mirror((0,1,0))

    # Full load-entry blocks preserve the existing M3 shoulder seats. The
    # lower part of each block runs directly into both channel chords.
    keeps=[box(x-16,y-10,5.5,32,20,13)
           for x in (-PIVOT_X-DX,PIVOT_X+DX) for y in (-57,57)]
    keeps += [box(x-8,y-15,23,16,30,25)
              for x in (-58,58) for y in (-46,46)]
    keeps += [box(-32,y-14,-1,64,28,15) for y in (-48,48)]

    # Open lower ladder: original pads and full-height crossmembers carry
    # the battery, with slender runners between them. No flexible strap is
    # introduced; the existing sled's zip-tie holes remain in the same place.
    keeps += [box(-111,y-2,0,184,4,4) for y in (-29,29)]
    keeps += [box(x-4,-56,0,8,112,4) for x in (-103,-62,62)]
    keeps += [box(x-6,y-5,0,12,10,5)
              for x in (-103,-79,-62,62) for y in (-30,30)]

    # The front board and camera deck becomes a 2.4-mm skin, with full
    # original four-mm bolt pads, two side rims and both diagonal roots.
    keeps += [box(57,-56,17.6,124,112,2.5)]
    keeps += [box(57,y-3,0,124,6,21) for y in (-50,50)]
    keeps += [box(55,y-5,-1,22,10,23) for y in (-38,38)]
    keeps += [box(x-6,y-6,14,12,12,9)
              for x,y in ((64,-31),(64,31),(94,-31),(94,31))]
    keeps += [box(107+CAMERA_SHIFT+DX-5,y-5,14,10,10,9) for y in (-13,13)]
    mask += united(keeps)
    rail=_rail_blank()
    rails=rail+rail.mirror((0,1,0))
    ladder=widen_flanks(lower_frame())
    nose=widen_flanks(stretch_band(prow(),0,103,118,DX,signs=(1,)))
    # Keep the complete original camera/control nose. Its thin diagonal
    # joins are more useful than the small mass saving of thinning it.
    chassis=((rails+ladder)^mask)+nose
    chassis -= united([vertical_hole(62,y,-1,8) for y in (-29,29)])
    result=split_chassis_parts(chassis,widen=widen_flanks)
    return [(n,s if 'splice' in n else s-_hip_floor_reliefs(),c) for n,s,c in result]


@lru_cache(maxsize=1)
def speed_hood_parts():
    """Open service guards retaining the four original mounting posts.

    Wide access openings replace the old near-continuous roof. The four Pi
    screw positions and the split-panel engagement remain unchanged. The
    guard is cosmetic/protective and is not a structural chassis member.
    """
    openings = []
    for x, width in ((-116, 73), (0, 92), (116, 73)):
        openings.append(rounded_xy(x, 0, width, 66, 40, 45, 5))
    # Broad side access, leaving continuous shoulders around every post.
    for x, width in ((-116, 67), (0, 80), (116, 67)):
        for y in (-44, 44):
            openings.append(rounded_xy(x, y, width, 13, 43, 40, 3))
    cuts = united(openings)
    # The existing rear-owned alignment tabs bridge the split at y=+/-25.
    # Retain their complete roots and an uninterrupted roof path to the rim.
    tabs = united([box(-11, y-10, 68, 20, 22, 12) for y in (-29, 29)])
    cuts -= tabs
    return [(name, solid-cuts, color) for name, solid, color in lightweight_hood_parts()]


@lru_cache(maxsize=1)
def speed_side_panels():
    """Keep the visible roll-servo shields and all original screw seats."""
    # The inward roof return is redundant because each roll servo has its
    # own structural saddle. The visible outer wall and screw seats stay.
    front = box(49, -74, 43, 57, 30, 31)
    cuts = united([front, front.mirror((0, 1, 0)),
                   front.mirror((1, 0, 0)),
                   front.mirror((1, 0, 0)).mirror((0, 1, 0))])
    return [(name, solid-cuts, color) for name, solid, color in lightweight_side_panels()]


@lru_cache(maxsize=1)
def speed_electronics_parts():
    """Open trays with preserved tie slots, mounting pads and WAGO clips."""
    result = []
    for name, solid, color in lightweight_electronics_parts():
        if name == 'Pi_case_sled':
            # A cased Pi bridges the perimeter; cross-ribs under its closed
            # case add mass without securing it. Retainers stay untouched.
            cuts = rounded_xy(3, 0, 108, 58, 35, 4.0, 5)
        elif name == 'WAGO_5V_shelf':
            # Small openings below the connector centres leave a continuous
            # ring of floor and all snap-arm roots, stops and polarity marks.
            cuts = united([rounded_xy(-92.8, y, 10, 11, 48.7, 3.1, 2)
                           for y in (-12.5, 12.5)])
        elif name == 'Battery_sled':
            # Thin only the long runners. Full mounting pads and the original
            # cross-bars carrying the battery zip ties remain 3 mm thick.
            cuts = united([box(-54, y-2.5, 3.9, 108, 5, .7) for y in (-28.5, 28.5)])
            keep = united([box(x-7, -40, 3, 14, 80, 9) for x in (-42, 42)])
            cuts -= keep
        elif name.startswith('Rear_'):
            # Broad internal slot, wholly inside the bolted perimeter. End
            # walls retain existing component tie eyes on both long sides.
            cuts = rounded_xy(-94, 0, 21, 46, solid.bounding_box()[2]-.1, 3.1, 3)
        else:
            cuts = rounded_xy(86.5, 0, 14, 49, solid.bounding_box()[2]-.1, 3.2, 3)
        result.append((name, solid-cuts, color))
    return result


def speed_body_parts():
    return (speed_chassis_parts() + speed_hood_parts()
            + speed_side_panels() + speed_electronics_parts())


def interface_checks():
    """Compare removed material against retained fastening/root regions."""
    checks = []
    old_parts = {n:s for n,s,_ in (lightweight_chassis_parts()+lightweight_hood_parts()
                                  +lightweight_side_panels()+lightweight_electronics_parts())}
    new_parts = {n:s for n,s,_ in speed_body_parts()}
    for name, old in old_parts.items():
        regions = []
        if name.startswith('Chassis_'):
            regions += [box(x-16, y-10, 6, 32, 20, 12)
                        for x in (-PIVOT_X-DX, PIVOT_X+DX) for y in (-57,57)]
            regions += [box(x-7, y-7, 23, 14, 14, 18)
                        for x in (-58,58) for y in (-39,39)]
            regions += [box(-32, y-14, -1, 64, 28, 14) for y in (-48,48)]
            regions += [box(x-6, y-6, 14, 12, 12, 9)
                        for x,y in ((64,-31),(64,31),(94,-31),(94,31))]
            regions += [box(107+CAMERA_SHIFT+DX-5, y-5, 14, 10, 10, 9) for y in (-13,13)]
        elif name.startswith('Vented_hood'):
            regions += [box(x-5, y-5, 42, 10, 10, 34)
                        for x in (-58,58) for y in (-39,39)]
            regions += [box(-9,y-4.5,69.5,17,9,5) for y in (-25,25)]
        elif 'side cover' in name:
            # All removal is confined to the hidden return above Z43; both
            # original side-fastener seats are at or below Z37.5.
            regions += [box(-190,-110,-18,380,220,60.5)]
        else:
            if name == 'Battery_sled': points=[(x,y) for x in (-62,62) for y in (-29,29)]
            elif name == 'Pi_case_sled': points=[(x,y) for x in (-58,58) for y in (-39,39)]
            elif name.startswith('Front_control'): points=[(x,y) for x in (64,94) for y in (-31,31)]
            else: points=[(x,y) for x in (-103,-79) for y in (-30,30)]
            z0=old.bounding_box()[2]
            regions += [box(x-5,y-5,z0-1,10,10,18) for x,y in points]
            if name=='WAGO_5V_shelf':
                # Compare the actual snap arms, hooks, stops and wire-port
                # ears; the deliberately windowed centre floor is excluded.
                for y in (-12.5,12.5):
                    regions += [box(-100,y+side*10.45-1.8,51.3,10,3.6,12)
                                for side in (-1,1)]
                    regions += [box(-84,y-9,51.3,3.5,18,12),
                                box(-104,y-9,51.3,2.5,18,12)]
        removed=old-new_parts[name]
        lost=(removed ^ united(regions)).volume() if regions else 0
        row={'part':name,'removed_from_protected_regions_mm3':lost}
        checks.append(row)
        if lost > .01:
            raise ValueError(f'Protected interface altered: {row}')
    return checks


def shoulder_bore_checks():
    """Verify open M3 bores after the new rail/gusset geometry is joined."""
    chassis=united([s for n,s,_ in speed_chassis_parts() if 'splice' not in n])
    rows=[]
    for station in (-PIVOT_X-DX,PIVOT_X+DX):
        for offset in (-9,9):
            x=station+offset
            bore=mf.Manifold.cylinder(12,1.65,circular_segments=28).rotate((90,0,0)).translate((x,65,12))
            for side,probe in (('left',bore),('right',bore.mirror((0,1,0)))):
                occupied=max(0,(chassis ^ probe).volume())
                rows.append({'x_mm':x,'side':side,'nominal_bore_diameter_mm':3.4,
                             'test_diameter_mm':3.3,'occupied_bore_mm3':occupied})
                if occupied>.01:
                    raise ValueError(f'M3 bore obstructed: {rows[-1]}')
    return rows


if __name__ == '__main__':
    import json
    from pathlib import Path
    groups = {}
    records = []
    for group, maker, previous in (
        ('chassis', speed_chassis_parts, lightweight_chassis_parts),
        ('hood', speed_hood_parts, lightweight_hood_parts),
        ('side_panels', speed_side_panels, lightweight_side_panels),
        ('electronics_trays', speed_electronics_parts, lightweight_electronics_parts),
    ):
        old = sum(s.volume() for _, s, _ in previous())
        parts = maker()
        new = sum(s.volume() for _, s, _ in parts)
        groups[group] = {'old_cm3': old/1000, 'new_cm3': new/1000,
                         'removed_percent': 100*(1-new/old)}
        for name, solid, _ in parts:
            bounds = solid.bounding_box()
            row = {'name': name, 'status': str(solid.status()),
                   'components': len(solid.decompose()),
                   'cm3': solid.volume()/1000,
                   'dimensions_mm': [bounds[i+3]-bounds[i] for i in range(3)]}
            records.append(row)
            if solid.status() != mf.Error.NoError or row['components'] != 1:
                raise ValueError(row)
    report = {'groups': groups, 'parts': records, 'interface_checks':interface_checks(),
              'shoulder_bore_checks':shoulder_bore_checks(),
              'interface_policy': 'All existing mounting coordinates retained; no new actuator, battery or electronics required.',
              'limitations': ['CAD connectivity checks only, not a strength proof.',
                              'Open hood is a service guard rather than a weather seal.',
                              'Actual mass requires slicing; model volume is not filament mass.']}
    path = Path(__file__).resolve().parents[1]/'speed_body_notes.json'
    path.write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2), flush=True)
