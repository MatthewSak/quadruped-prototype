"""DIYmore DM996 visual envelope, stock round horn and sample mounting hardware.

Millimetres. Horn mating face is z=0, output shaft points toward +Z
and most of the housing extends toward -X. Dimensions combine the
rough catalogue envelope with the project's measured horn web and
ear depth. The selected horn-hole pair uses the nominal four-dot coupon
spacing reported to fit on 2026-11-18. The ear pattern, spline and remaining
horn holes are visual estimates.

Reference photos are in work/dm996-catalog-inspection.jpg and
work/dm996-six-pack-catalog.jpg. The measurements and assumptions are
documented in work/horn_fit_pack/START_HERE.txt and
outputs/DM996_round_horn_fit/START_HERE.md.
"""

from math import cos, pi, sin

import manifold3d as mf


CASE_X = (-30.0, 10.0)
CASE_WIDTH = 19.0
CASE_BASE_Z = -43.0
CASE_TOP_Z = -5.5
EAR_BOTTOM_Z = -18.2
EAR_TOP_Z = -15.5
EAR_BOLTS = tuple((x, y) for x in (-34.0, 14.0) for y in (-5.0, 5.0))
HORN_DIAMETER = 20.0
HORN_WEB = 2.0
HORN_HOLE_SPACING = 15.0
HORN_PAIR = (-HORN_HOLE_SPACING / 2, HORN_HOLE_SPACING / 2)

THREADED_STEEL = "#bac5ca"
WASHER_STEEL = "#92a7b3"
NUT_STEEL = "#9caab1"


def _cylinder(radius, bottom, top, x=0.0, y=0.0, sides=28):
    return mf.Manifold.cylinder(top-bottom, radius, circular_segments=sides).translate((x, y, bottom))


def _rounded_rectangle(width, length, radius, x=0.0, y=0.0):
    return mf.CrossSection.square((width-2*radius, length-2*radius), center=True).offset(
        radius, circular_segments=24).translate((x, y))


def _rounded_prism(width, length, radius, x, y, bottom, top):
    return _rounded_rectangle(width, length, radius, x, y).extrude(top-bottom).translate((0, 0, bottom))


def _through_hole(x, y, radius, bottom, top):
    return _cylinder(radius, bottom-.05, top+.05, x, y)


def servo_case_parts():
    """Housing, four open ear slots, caps, and surface markings."""
    width = CASE_X[1]-CASE_X[0]
    mid = (CASE_X[0]+CASE_X[1])/2
    main = _rounded_prism(width, CASE_WIDTH, .78, mid, 0, -39.9, -11.4)
    cap = _rounded_prism(width-.45, CASE_WIDTH-.45, .93, mid, 0, CASE_BASE_Z, -39.9)
    top = _rounded_prism(width-.35, CASE_WIDTH-.35, .9, mid, 0, -11.4, -7.0)
    gear_cap = _rounded_prism(37.5, 16.8, 1.3, -9.7, 0, -7.0, CASE_TOP_Z)
    gear_cap -= _cylinder(1.43, -6.75, CASE_TOP_Z+.04)
    collar = _cylinder(5.45, CASE_TOP_Z, -4.5)-_cylinder(3.23, CASE_TOP_Z-.05, -4.45)
    ears = _rounded_prism(7.65, CASE_WIDTH, .68, -33.175, 0, EAR_BOTTOM_Z, EAR_TOP_Z)
    ears += _rounded_prism(7.65, CASE_WIDTH, .68, 13.175, 0, EAR_BOTTOM_Z, EAR_TOP_Z)
    for x, y in EAR_BOLTS:
        direction = -1 if x < 0 else 1
        slot = mf.Manifold.cube((5.5, 2.25, 3.1)).translate(
            (x-5.5 if direction<0 else x, y-1.125, EAR_BOTTOM_Z-.15))
        ears -= _through_hole(x, y, 2.0, EAR_BOTTOM_Z, EAR_TOP_Z)+slot
    main += ears
    label = _rounded_prism(15, 11, .6, -17.2, 0, CASE_TOP_Z, -5.40)
    stripe = _rounded_prism(12.5, 5.0, .40, -17.2, 0, -5.40, -5.24)
    return [
        ("DM996 housing and mounting ears", main, "#303138"),
        ("DM996 bottom cap", cap, "#24272e"),
        ("DM996 top cap", top+gear_cap+collar, "#3b3e46"),
        ("DM996 label border", label, "#57545a"),
        ("DM996 yellow label", stripe, "#dca94e"),
    ]


def output_spline():
    """Illustrative flutes. Tooth geometry is for the view only."""
    spline = []
    for tooth in range(25):
        for i, radius in enumerate((2.70, 3.06, 3.06, 2.70)):
            angle = 2*pi*(tooth+(i+.5)/4)/25
            spline.append((radius*cos(angle), radius*sin(angle)))
    solid = mf.CrossSection([spline]).extrude(3.63).translate((0, 0, CASE_TOP_Z))
    return solid - _cylinder(1.42, CASE_TOP_Z-.05, -1.82)


def stock_round_horn():
    """20 mm stock form with a coupon-selected opposed mounting pair."""
    disk = _cylinder(HORN_DIAMETER/2, -HORN_WEB, 0, sides=52)
    underside_boss = _cylinder(4.05, -4.2, -HORN_WEB+.05)
    horn = disk + underside_boss
    horn -= _cylinder(3.15, -4.25, -1.87) + _cylinder(1.57, -1.88, .04)
    horn -= _cylinder(2.60, -1.04, .04)
    for cardinal in range(4):
        for offset in (-1, 0, 1):
            angle = cardinal*pi/2+offset*pi/7.3
            radius = HORN_HOLE_SPACING / 2 if offset == 0 else 7.60
            # Candidate no-drill clearance for M1.4 at the chosen pair.
            hole_radius = .80 if offset==0 else .72
            horn -= _through_hole(radius*cos(angle), radius*sin(angle), hole_radius, -HORN_WEB, 0)
    return horn


def original_center_screw():
    shaft = _cylinder(1.39, -6.7, -.95)
    flange = _cylinder(2.48, -.99, .12)
    cap = mf.Manifold.cylinder(.38, 2.48, 1.87, circular_segments=28).translate((0, 0, .1))
    grooves = mf.Manifold.cube((2.65, .55, .36), center=True).translate((0, 0, .38))
    grooves += mf.Manifold.cube((.55, 2.65, .36), center=True).translate((0, 0, .38))
    return shaft+flange+cap-grooves


def servo_parts():
    """Return (name, mesh, color) records for the DM996, horn and center screw."""
    return servo_case_parts()+[
        ("DM996 brass output spline", output_spline(), "#cf954b"),
        ("Stock round plastic horn", stock_round_horn(), "#353942"),
        ("Original horn center screw", original_center_screw(), "#616f7b"),
    ]


def joint_hardware_parts(adapter_thick=3.4):
    """Two M1.4×8 pan-head bolts, Ø3 washers and nuts for a through-bolted adapter."""
    washers, screws, nuts = [], [], []
    head_base = adapter_thick+.3
    for x in HORN_PAIR:
        washer = _cylinder(1.5, adapter_thick, head_base, x)-_through_hole(x, 0, .78, adapter_thick, head_base)
        washers.append(washer)
        shaft = _cylinder(.69, head_base-8.0, head_base+.05, x)
        cap = mf.Manifold.cylinder(.64,1.25,.98,circular_segments=28).translate((x,0,head_base))
        slot = mf.Manifold.cube((1.60,.39,.32),center=True).translate((x,0,head_base+.52))
        slot += mf.Manifold.cube((.39,1.60,.32),center=True).translate((x,0,head_base+.52))
        screws.append(shaft+cap-slot)
        nuts.append(_cylinder(1.155,-3.2,-2,x,sides=6)-_through_hole(x,0,.70,-3.2,-2.0))
    return [
        ("Two M1.4 × 8 mm screws", mf.Manifold.batch_boolean(screws,mf.OpType.Add), THREADED_STEEL),
        ("Two flat M1.4 washers", mf.Manifold.batch_boolean(washers,mf.OpType.Add), WASHER_STEEL),
        ("Two M1.4 nuts", mf.Manifold.batch_boolean(nuts,mf.OpType.Add), NUT_STEEL),
    ]
