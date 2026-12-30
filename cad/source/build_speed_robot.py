"""Build DM996 Speed RevG without changing any released revision.

Use the system Python with NumPy loaded before the CAD dependency path.
The existing exporter supplies shared STL/print-orientation/render helpers.
"""
from pathlib import Path
import json
import shutil
import sys
import numpy as np

LOCAL = Path(__file__).resolve().parent
ROOT = LOCAL.parent
PORTABLE = (LOCAL/'speed_legs.py').exists()
sys.path[:0] = [str(LOCAL), str(ROOT/'work/wago-mesh-deps'),
               str(LOCAL if PORTABLE else ROOT/'work/original_dog')]
existing_pillow = ROOT/'work/cad-env/lib/python3.12/site-packages'
if existing_pillow.exists():
    sys.path.append(str(existing_pillow))

import manifold3d as mf
from build_light_robot import write_stl, orient, corner_copies, components, render
from speed_chassis import speed_body_parts
from speed_legs import (front_leg_parts, installed_leg_parts, speed_leg_layout,
                        neutral_kinematics, pose_part)
from camera import camera_parts
from dm996_visual import servo_parts, joint_hardware_parts
from long_chassis import DX

OUT = ROOT/'Regenerated' if PORTABLE else ROOT/'outputs/DM996_Speed_RevG'


def actuator_parts(pose=None):
    pose = pose or {}
    shoulder,knee = speed_leg_layout()
    records=[]
    for joint,spec,case_section,horn_section,thickness in (
        ('Roll',shoulder['roll'],'fixed','carrier',3.6),
        ('Hip',shoulder['hip'],'carrier','upper',3.4),
        ('Knee',knee,'lower','upper',3.4),
    ):
        for name,solid,color in servo_parts():
            section=horn_section if name.startswith(('Stock','Original')) else case_section
            records.append((f'{joint}_{name}',pose_part(spec['place'](solid),section,**pose),color))
        for name,solid,color in joint_hardware_parts(thickness):
            records.append((f'{joint}_{name}',pose_part(spec['place'](solid),horn_section,**pose),color))
    return corner_copies(records)


def installed_parts(pose=None):
    body=[p for p in speed_body_parts() if not p[0].startswith('Vented_hood')]
    return (body+[(n,s.translate((DX,0,0)),c) for n,s,c in camera_parts()]
            +installed_leg_parts(**(pose or {})))


def main():
    OUT.mkdir(exist_ok=True)
    prints=OUT/'Print_parts';prints.mkdir(exist_ok=True)
    first=OUT/'PRINT_FIRST_one_leg';first.mkdir(exist_ok=True)
    optional_dir=OUT/'Optional_covers';optional_dir.mkdir(exist_ok=True)
    for stale in prints.glob('Vented_hood*.stl'):
        stale.unlink()  # Earlier generated covered preview; now optional.
    baseline={n:s for n,s,c in front_leg_parts(thigh=118,shin=26,roll=0)}
    installed=installed_parts()
    rows=[]
    optional_rows=[]
    for name,solid,color in speed_body_parts():
        if not name.startswith('Vented_hood'):continue
        placed=orient(name,solid)
        filename=name.replace(' ','_')+'.stl'
        write_stl(optional_dir/filename,[(name,placed,color)])
        b=placed.bounding_box()
        optional_rows.append({'name':name,'file':filename,'cad_volume_cm3':solid.volume()/1000,
                              'dimensions_mm':[round(b[i+3]-b[i],3) for i in range(3)]})
    for name,solid,color in installed:
        if solid.status()!=mf.Error.NoError or len(solid.decompose())!=1:
            raise ValueError(f'Invalid/disconnected part: {name}')
        print_solid=solid
        if name.startswith(('Front_','Rear_')) and name.split('_',2)[2] in baseline:
            print_solid=baseline[name.split('_',2)[2]]
            if name.startswith('Rear_'):print_solid=print_solid.mirror((1,0,0))
            if '_left_' in name:print_solid=print_solid.mirror((0,1,0))
        placed=orient(name,print_solid)
        filename=name.replace(' ','_')+'.stl'
        dropped=write_stl(prints/filename,[(name,placed,color)])
        if name.startswith('Front_right_'):shutil.copyfile(prints/filename,first/filename)
        b=placed.bounding_box()
        rows.append({'name':name,'file':filename,'cad_volume_cm3':solid.volume()/1000,
                     'dimensions_mm':[round(b[i+3]-b[i],3) for i in range(3)],
                     'components':len(solid.decompose()),'status':str(solid.status()),
                     'dropped_zero_area_facets':dropped})
    motors=actuator_parts()
    visible=installed+motors+components()
    ground=min(s.bounding_box()[2] for _,s,c in visible)
    write_stl(OUT/'Assembled_with_components.stl',[(n,s.translate((0,0,-ground)),c) for n,s,c in visible])
    optional=[p for p in speed_body_parts() if p[0].startswith('Vented_hood')]
    write_stl(OUT/'Assembled_with_optional_covers.stl',[(n,s.translate((0,0,-ground)),c) for n,s,c in visible+optional])
    leg=[p for p in installed+motors if p[0].startswith('Front_right_')]
    write_stl(OUT/'One_leg_assembled.stl',leg)
    report={'revision':'DM996 Speed RevG','nominal_body_mm':[360,128,74],
            'kinematics':neutral_kinematics(),'printed_parts':rows,'printed_piece_count':len(rows),
            'optional_covers':optional_rows,
            'configuration':'Open service frame with roll-servo shields; optional top covers omitted.',
            'interfaces':'Same stock-horn 15mm pair, M1.4 fasteners, case mounts and rail coordinates as RevF.',
            'limitations':['Slicer material totals are separate from CAD volume.',
                'Hardware dimensions remain partly unmeasured; physical fit governs.',
                'No structural strength, motor endurance or maximum-speed certification.',
                'Full folding, cabling and balanced dynamic trotting remain to be tested.']}
    (OUT/'Geometry_report.json').write_text(json.dumps(report,indent=2)+'\n')
    print(f'Exported {len(rows)} connected print solids, assembled STL and first-leg preview.',flush=True)
    render(visible,OUT/'Preview.png')
    render(visible,OUT/'Side_view.png',side=True)
    render(leg,OUT/'One_leg_preview.png')
    print('Rendered current RevG geometry.',flush=True)


if __name__=='__main__':
    main()
