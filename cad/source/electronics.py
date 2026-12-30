"""Open electronics shelves and a battery cradle for the chassis.

All dimensions are millimetres. X points toward the camera, Z is up.
Component envelopes below are layout references rather than measured models.
"""

import manifold3d as mf


TRAY = "#396365"
BATTERY = "#535765"
CASE = "#293a40"
POWER = "#5f6d6d"
BOARD = "#497b67"
CONNECTOR = "#758688"
LEVER = "#cb8658"


def slab(x, y, z, width, depth, height):
    return mf.Manifold.cube((width, depth, height)).translate((x-width/2, y-depth/2, z))


def profile(points, z, height):
    return mf.CrossSection([points]).extrude(height).translate((0, 0, z))


def bolt(x, y, z):
    return mf.Manifold.cylinder(10, 1.7, circular_segments=24).translate((x, y, z))


def hole_pattern(xs, ys, z):
    return mf.Manifold.batch_boolean([bolt(x,y,z) for x in xs for y in ys], mf.OpType.Add)


def combine(parts):
    return mf.Manifold.batch_boolean(parts, mf.OpType.Add)


def rounded_opening(x, y, z, width, depth, radius, height=5):
    shape = mf.CrossSection.square((width-2*radius, depth-2*radius), center=True)
    shape = shape.offset(radius, circular_segments=20)
    return shape.extrude(height).translate((x, y, z))


def battery_sled():
    # Two bays with tie eyes hold the 132 x 43 mm nominal pack. Each tie
    # passes beneath a crossmember between the chassis floor rails.
    runners = [slab(0,y,4,133,5,3) for y in (-28.5,28.5)]
    end_bars = [slab(x,0,4,10.5,59,3) for x in (-62,62)]
    mount_pads = [slab(x,y,4,11,9,3) for x in (-62,62) for y in (-29,29)]
    tie_bars = [slab(x,0,4,11,59,3) for x in (-42,42)]
    # The end stops leave clearance for the battery lead between them.
    stays = [slab(x,y,4,2.6,8,7.5) for x in (-68.05,68.05) for y in (-14,14)]
    side_guides = [slab(x,y,4,5.5,7.5,7) for x in (-52,52) for y in (-26.25,26.25)]
    tie_eyes = [rounded_opening(x,y,3,6.5,2.8,1) for x in (-42,42) for y in (-24,24)]
    deck = combine(runners + end_bars + mount_pads + tie_bars + stays + side_guides)
    return deck - combine(tie_eyes) - hole_pattern((-62,62),(-29,29),3)


def pi_sled():
    corners = [(-65,-34),(-57,-44),(57,-44),(65,-34),(65,34),
               (57,44),(-57,44),(-65,34)]
    tray = profile(corners,36,3)
    vents = [rounded_opening(x,0,35,23,55,3) for x in (-38,-12,14,40)]
    straps = [slab(x,y,35,13,3.4,5) for x in (-25,43) for y in (-34,34)]
    retainers = [slab(x,y,38.8,12,2.8,4.0) for x in (-29,44) for y in (-33.4,33.4)]
    return (tray-combine(vents+straps)-hole_pattern((-58,58),(-39,39),35)) + combine(retainers)


def rear_outline(z):
    return profile([(-110,-34),(-77,-34),(-75,-28),(-75,28),
                    (-77,34),(-110,34),(-113,28),(-113,-28)],z,2.6)


def rear_shelf(z):
    deck = rear_outline(z)
    ties = [slab(x, y, z-1, 2.8, 9, 5) for x in (-109,-77) for y in (-19,0,19)]
    vents = [rounded_opening(-94,y,z-1,22,21,3) for y in (-13.5,13.5)]
    return deck - combine(ties+vents) - hole_pattern((-103,-79),(-30,30),z-1)


def wago_mount():
    z = 49
    deck = rear_outline(z)
    shell_floor = z+2.6
    for y in (-12.5,12.5):
        # Wire ports face toward -X. Offset spring arms clear the lever
        # swing and the front mouth remains accessible for release.
        stop = slab(-82.4,y,shell_floor-0.2,1.8,16.5,3.8)
        arms = []
        for side in (-1,1):
            # Centered on the side walls of the 19.1 mm connector pocket.
            root = y+side*10.45
            base = slab(-95.5,root,shell_floor-0.2,8,1.8,9.8)
            hook_center = y+side*9.35
            tooth = slab(-95.5,hook_center,shell_floor+8.45,7.8,1.35,1.15)
            arms.append(base+tooth)
        front_ears = [slab(-102.9,y+offset,shell_floor-0.2,1.25,3.0,1.55) for offset in (-7.1,7.1)]
        deck = deck + combine([stop,*arms,*front_ears])
    plus = [slab(-78,12.5,z+2.4,4.8,1.1,0.7), slab(-78,12.5,z+2.4,1.1,4.8,0.7)]
    minus = slab(-78,-12.5,z+2.4,1.1,4.8,0.7)
    return (deck+combine(plus+[minus])-hole_pattern((-103,-79),(-30,30),z-1)
            -combine([slab(-107,y,z-1,4,9,5) for y in (-18,18)]))


def logic_shelf(z):
    tray = profile([(60,-28),(63,-36),(98,-36),(102,-27),
                    (102,27),(98,36),(63,36),(60,28),(71,27),(71,-27)],z,2.8)
    ties = [slab(x,y,z-1,2.7,10,5) for x in (73.5,99.5) for y in (-15,0,15)]
    flow = [slab(86.5,y,z-1,15,2.5,5) for y in (-21,-14,-7,0,7,14,21)]
    relief = [slab(63,y,z-1,6,4,5) for y in (-36.9,36.9)]
    return tray - combine(ties+flow+relief) - hole_pattern((64,94),(-31,31),z-1)


def electronics_parts():
    return [
        ("Battery_sled",battery_sled(),TRAY),
        ("Pi_case_sled",pi_sled(),TRAY),
        ("Rear_power_shelf_lower",rear_shelf(4),TRAY),
        ("Rear_power_shelf_upper",rear_shelf(19),TRAY),
        ("Rear_logic_supply_shelf",rear_shelf(34),TRAY),
        ("WAGO_5V_shelf",wago_mount(),TRAY),
        ("Front_control_shelf_lower",logic_shelf(20),TRAY),
        ("Front_control_shelf_upper",logic_shelf(33),TRAY),
    ]


def spacer_set():
    """Show clearance for off-the-shelf M3 sleeves used between stacks."""
    parts = []
    for rack, xs, ys, spans in (("rear",(-103,-79),(-30,30),((6.6,19),(21.6,34),(36.6,49))),
                               ("front",(64,94),(-31,31),((22.8,33),))):
        for level,(start,end) in enumerate(spans, 1):
            for x in xs:
                for y in ys:
                    axis = (x,y,start)
                    shell = mf.Manifold.cylinder(end-start,2.7,circular_segments=16).translate(axis)
                    bore = mf.Manifold.cylinder(end-start+2,1.7,circular_segments=16).translate((x,y,start-1))
                    parts.append((f"M3_{rack}_{level}_{x}_{y}",shell-bore,"#899391"))
    return parts


def hardware_proxies():
    pack = slab(0,0,7,132,43,25)
    cased_pi = slab(7.5,0,39,93,62,31)
    parts = [
        ("Battery_envelope",pack,BATTERY),
        ("CanaKit_case_envelope",cased_pi,CASE),
        ("Lower_servo_UBEC",slab(-93.5,0,6.6,36,51,8),POWER),
        ("Upper_servo_UBEC",slab(-93.5,0,21.6,36,51,8),POWER),
        ("Five_volt_regulator_envelope",slab(-92,0,36.6,31,41,11),POWER),
        ("PCA9685_envelope",slab(86.5,0,22.8,27,55.8,6),BOARD),
        ("ESP32_envelope",slab(86.5,0,35.8,27,47,8),BOARD),
    ]
    for y in (-12.5,12.5):
        parts.append((f"WAGO_block_{y}",slab(-92.8,y,51.6,18.6,18.8,8.4),CONNECTOR))
        for i in (-1,0,1):
            parts.append((f"Lever_{y}_{i}",slab(-94.5,y+i*5.5,60,9,3.1,1.2),LEVER))
    return parts+spacer_set()
