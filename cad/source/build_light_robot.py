"""Export the lighter DM996 quadruped prototype and its exact CAD preview.

Run using the existing Python3.12 environment; output is a separate revision.
"""
from pathlib import Path
import json
import shutil
import struct
import sys

ROOT = Path(__file__).resolve().parents[1]
LOCAL_SOURCE=Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT/'work/wago-mesh-deps'))
sys.path.insert(0, str(LOCAL_SOURCE if (LOCAL_SOURCE/'light_legs.py').exists()
                       else ROOT/'work/original_dog'))

import manifold3d as mf
import numpy as np
from body import united
from camera import camera_parts, camera_proxy
from electronics import hardware_proxies
from light_chassis import lightweight_body_parts
from light_legs import (front_leg_parts, installed_leg_parts, lightweight_leg_layout,
                        neutral_kinematics, pose_part)
from covered_roll import covered_saddle
from dm996_visual import servo_parts, joint_hardware_parts
from legs import PIVOT_X
from long_chassis import DX

OUT = ROOT/'Regenerated' if (LOCAL_SOURCE/'light_legs.py').exists() else ROOT/'outputs/DM996_Light_RevF'
FACET = np.dtype([('normal','<f4',(3,)), ('vertices','<f4',(3,3)), ('attribute','<u2')])


def cleaned(solid):
    return solid.as_original().set_tolerance(.008).simplify(.008)


def write_stl(path, parts):
    faces = []
    for _, solid, _ in parts:
        mesh = cleaned(solid).to_mesh()
        faces.append(np.asarray(mesh.vert_properties[mesh.tri_verts,:3], dtype=np.float64))
    cells = np.concatenate(faces)
    normal = np.cross(cells[:,1]-cells[:,0], cells[:,2]-cells[:,0])
    lengths = np.linalg.norm(normal,axis=1)
    keep = lengths>1e-10
    cells, normal, lengths = cells[keep],normal[keep],lengths[keep]
    data=np.zeros(len(cells),dtype=FACET)
    data['normal']=normal/lengths[:,None]
    data['vertices']=cells
    with path.open('wb') as file:
        file.write(path.stem.encode('ascii').ljust(80,b'\0')[:80])
        file.write(struct.pack('<I',len(data)))
        file.write(data.tobytes())
    return int(np.count_nonzero(~keep))


def orient(name, solid):
    if name.startswith('Vented_hood'):
        solid=solid.rotate((180,0,0))
    elif name.endswith(('Upper_leg','Lower_leg','Foot')):
        solid=solid.rotate((-90 if '_left_' in name else 90,0,0))
    elif 'side cover' in name:
        solid=solid.rotate((90,0,0))
    elif name.endswith('Roll_carrier'):
        solid=solid.rotate((0,-90 if name.startswith('Rear_') else 90,0))
    x0,y0,z0,x1,y1,z1=solid.bounding_box()
    dims=np.array((x1-x0,y1-y0,z1-z0))
    if dims[1]>140 and dims[0]<=140:
        solid=solid.rotate((0,0,90))
        x0,y0,z0,x1,y1,z1=solid.bounding_box()
        dims=np.array((x1-x0,y1-y0,z1-z0))
    if np.any(dims>np.array((220,140,130))):
        raise ValueError(f'Dreamer clearance: {name}: {dims}')
    return solid.translate((-(x0+x1)/2,-(y0+y1)/2,-z0))


def corner_copies(parts):
    output=[]
    for name, solid, color in parts:
        for corner,rear,left in (('Front_right',False,False),('Front_left',False,True),
                                 ('Rear_right',True,False),('Rear_left',True,True)):
            copy=solid.mirror((1,0,0)) if rear else solid
            if left: copy=copy.mirror((0,1,0))
            output.append((f'{corner}_{name}',copy,color))
    return output


def actuator_parts():
    shoulder,knee=lightweight_leg_layout()
    output=[]
    for joint,spec,case_section,horn_section,thickness in (
        ('Roll',shoulder['roll'],'fixed','carrier',3.6),
        ('Hip',shoulder['hip'],'carrier','upper',3.4),
        ('Knee',knee,'lower','upper',3.4),
    ):
        for name,solid,color in servo_parts():
            section=horn_section if name.startswith(('Stock','Original')) else case_section
            output.append((f'{joint}_{name}',pose_part(spec['place'](solid),section),color))
        for name,solid,color in joint_hardware_parts(thickness):
            output.append((f'{joint}_{name}',pose_part(spec['place'](solid),horn_section),color))
    return corner_copies(output)


def components():
    # These are visual envelopes, not additional printed material.
    proxies=[]
    for name,solid,color in hardware_proxies():
        proxies.append((name,solid,color))
    for name,solid,color in camera_proxy():
        proxies.append((name,solid.translate((DX,0,0)),color))
    return proxies


def render(parts, path, *, side=False):
    from PIL import Image
    from render import rasterize
    verts=np.concatenate([np.asarray(s.to_mesh().vert_properties[:,:3],dtype=float)
                          for _,s,_ in parts])
    low,high=verts.min(axis=0),verts.max(axis=0)
    center=(low+high)/2
    direction=np.array((0,-1,.07) if side else (335,-615,270),dtype=float)
    direction/=np.linalg.norm(direction)
    right=np.cross((0,0,1),direction);right/=np.linalg.norm(right)
    up=np.cross(direction,right)
    frame=np.stack((right,-up,direction)).T
    projected=(verts-center)@frame
    width,height=1200,850
    scale=min((width-90)/np.ptp(projected[:,0]),(height-90)/np.ptp(projected[:,1]))
    offset=np.array((width/2,height/2))-(projected[:,:2].min(axis=0)+projected[:,:2].max(axis=0))*scale/2
    canvas=np.full((height,width,3),(239,242,241),dtype=np.uint8)
    depth=np.full((height,width),-np.inf,dtype=np.float32)
    sun=np.array((-.35,-.65,.68));fill=np.array((.72,-.60,.35))
    for _,solid,color in parts:
        mesh=solid.to_mesh()
        vertices=np.asarray(mesh.vert_properties[:,:3],dtype=float)
        triangles=vertices[mesh.tri_verts]
        normals=np.cross(triangles[:,1]-triangles[:,0],triangles[:,2]-triangles[:,0])
        front=(normals@direction)>1e-8
        normals=normals[front];normals/=np.linalg.norm(normals,axis=1)[:,None]
        patches=((vertices-center)@frame)[mesh.tri_verts[front]]
        patches[:,:,:2]=patches[:,:,:2]*scale+offset
        intensity=.52+.45*np.maximum(0,normals@sun)+.22*np.maximum(0,normals@fill)
        rgb=np.array([int(color[i:i+2],16) for i in (1,3,5)])
        colors=np.clip(intensity[:,None]*rgb,0,255).astype(np.uint8)
        for patch,finish in zip(patches,colors):rasterize(patch,finish,canvas,depth)
    Image.fromarray(canvas).save(path)


def main():
    OUT.mkdir(exist_ok=True)
    prints=OUT/'Print_parts';prints.mkdir(exist_ok=True)
    first=OUT/'PRINT_FIRST_one_leg';first.mkdir(exist_ok=True)
    body=lightweight_body_parts()+[(n,s.translate((DX,0,0)),c) for n,s,c in camera_parts()]
    leg=installed_leg_parts()
    installed=body+leg
    shoulder,knee=lightweight_leg_layout()
    base_leg={'Roll_saddle':covered_saddle(shoulder['roll_saddle'][1]),
              'Roll_carrier':shoulder['carrier'][1],
              'Upper_leg':knee['parts']['thigh'],'Lower_leg':knee['parts']['shin'],
              'Foot':knee['foot'][1]}
    records=[]
    for name,solid,color in installed:
        if solid.status()!=mf.Error.NoError or len(solid.decompose())!=1:
            raise ValueError(f'Invalid/disconnected print part: {name}')
        # Undo assembly posture for printing: the original broad link faces
        # should not retain the assembly roll angle above the print bed.
        print_solid=solid
        if name.startswith(('Front_','Rear_')) and name.split('_',2)[2] in base_leg:
            print_solid=base_leg[name.split('_',2)[2]]
            if name.startswith('Rear_'):print_solid=print_solid.mirror((1,0,0))
            if '_left_' in name:print_solid=print_solid.mirror((0,1,0))
        placed=orient(name,print_solid)
        filename=name.replace(' ','_')+'.stl'
        dropped=write_stl(prints/filename,[(name,placed,color)])
        if name.startswith('Front_right_'):
            shutil.copyfile(prints/filename,first/filename)
        b=placed.bounding_box()
        records.append(dict(name=name,file=filename,cad_volume_cm3=solid.volume()/1000,
                            dimensions_mm=[round(b[i+3]-b[i],3) for i in range(3)],
                            source_status=str(solid.status()),components=len(solid.decompose()),
                            dropped_zero_area_facets=dropped))
    motors=actuator_parts()
    visible=installed+motors+components()
    ground=min(s.bounding_box()[2] for _,s,_ in visible)
    assembled=[(n,s.translate((0,0,-ground)),c) for n,s,c in visible]
    write_stl(OUT/'Assembled_with_components.stl',assembled)
    first_leg=[p for p in leg+motors if p[0].startswith('Front_right_')]
    write_stl(OUT/'One_leg_assembled.stl',first_leg)
    print('Exported',len(records),'printed parts and assembled previews.',flush=True)
    render(visible,OUT/'Preview.png')
    render(visible,OUT/'Side_view.png',side=True)
    render(first_leg,OUT/'One_leg_preview.png')
    summary={'revision':'DM996 Light RevF','nominal_body_mm':[360,128,74],
             'kinematics':neutral_kinematics(),'printed_parts':records,
             'printed_piece_count':len(records),
             'assumptions':['Stock horn pair remains15mm; unmeasured case/ear envelopes remain approximate.',
                            'Rear legs mirror front aboutX, making neutral foot rectangle centered.',
                            'Geometric stance angles require individual servo calibration.',
                            'Print supports, material strength, endurance and physical walking remain bench tests.']}
    (OUT/'Geometry_report.json').write_text(json.dumps(summary,indent=2)+'\n')
    print('Rendered previews and saved geometry report.',flush=True)


if __name__=='__main__':main()
