"""RevG engineering screen; not a balanced-gait or performance prediction.

Keeps the existing exact joint/pad kinematics. A diagonal 50%-duty trot is
screened under an assumed 15 kgf.cm / 0.13 s-per-60-degree linear actuator
curve. Contact forces are assumptions. Point-mass leg dynamics provide a
sensitivity allowance, not measured link inertias or a full dynamics model.
"""
from pathlib import Path
import argparse
import json
import math
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'work'))
import numpy as np
from types import SimpleNamespace

# Exact frame records copied from the RevF walk_mesh.json export. Keep this
# screen self-contained: existing source/cache files may be cloud placeholders.
kin=SimpleNamespace(
    P={'roll':[77.25,-68.,12.], 'hip':[92.25,-89.9,-16.],
       'knee':[41.5470712191,-127.,-111.358340029]},
    OFF=[18.68445,-7.,0.],
    CONTACT=[157.90412668485,-128.533334300385,-172.609205365079],
    BODY_H=243.89793395996094,
    DATA={'footContactNeutral':[92.57132466634114,-108.9845962524414,-243.76678721110],
          'footMinZNeutral':-243.89793395996094})

def _rotate(p,o,a,axis):
    x,y,z=np.asarray(p)-o;c,s=math.cos(math.radians(a)),math.sin(math.radians(a))
    return [c*x+s*z+o[0],y+o[1],-s*x+c*z+o[2]] if axis=='y' else [x+o[0],c*y-s*z+o[1],s*y+c*z+o[2]]

def _transform(p,q,section='lower'):
    if section=='lower':p=_rotate(p,kin.P['knee'],q[1]-26-(q[0]-118),'y')
    if section in ('upper','lower'):p=_rotate(p,kin.P['hip'],q[0]-118,'y')
    p=_rotate(p,kin.P['roll'],q[2],'x')
    return (np.asarray(p)+kin.OFF).tolist()

def _ik(target,q):
    q=np.asarray(q,dtype=float).copy()
    for _ in range(8):
        f=np.asarray(_transform(kin.CONTACT,q));err=np.asarray(target)-f
        if np.linalg.norm(err)<1e-6:break
        jac=np.zeros((3,3))
        for i in range(3):
            qq=q.copy();qq[i]+=.01
            jac[:,i]=(np.asarray(_transform(kin.CONTACT,qq))-f)/.01
        q+=np.clip(np.linalg.solve(jac,err),-10,10)
    return q.tolist()

kin.S=lambda u:u*u*u*(10+u*(-15+6*u))
kin.transform=_transform
kin.ik=_ik

STALL = 15.0
NO_LOAD = 60/.13
G = 9.80665
JOINTS = ('pitch','knee','roll')
S = kin.S
CONTACT_Z = kin.DATA['footContactNeutral'][2]-kin.DATA['footMinZNeutral']
NEUTRAL_X = kin.DATA['footContactNeutral'][0]
NEUTRAL_Y = kin.DATA['footContactNeutral'][1]


def sample_path(speed, height_drop, samples=1200):
    step = 80.0
    cycle = step/(speed*1000)
    swing_time = cycle/2
    times = np.linspace(-cycle,2*cycle,3*samples+1)
    rows = []
    # The mirrored rear stance has reversed canonical X velocity.
    for sx in (1,-1):
        qs = [118.,74.,6.]
        poses=[];targets=[];swing_flags=[];residual=0
        for t in times:
            k=math.floor(t/cycle);u=t-k*cycle
            swing=u<swing_time
            fraction=S(u/swing_time) if swing else 1
            lift_u=(2*u/swing_time if u/swing_time<=.5 else 2-2*u/swing_time) if swing else 0
            world_x=sx*NEUTRAL_X-step/4+k*step+step*fraction
            target=[sx*(world_x-speed*1000*t),NEUTRAL_Y,
                    CONTACT_Z+6*S(lift_u)-kin.BODY_H+height_drop]
            qs=kin.ik(target,qs)
            residual=max(residual,math.dist(kin.transform(kin.CONTACT,qs),target))
            poses.append(qs[:]);targets.append(target);swing_flags.append(swing)
        q=np.array(poses);target=np.array(targets)
        actuator_q=np.column_stack((q[:,0],q[:,1]-q[:,0],q[:,2]))
        velocity=np.gradient(actuator_q,times,axis=0)
        accel=np.gradient(velocity,times,axis=0)
        use=(times>=0)&(times<cycle)
        rows.append(dict(sx=sx,times=times,q=q,target=target,velocity=velocity,
                         acceleration=accel,swing=np.array(swing_flags),use=use,residual=residual))
    return cycle,swing_time,rows


def point_mass_dynamics(row, masses_g):
    """Lumped moving mass proxy; also evaluated at twice nominal mass.

    Centres are assumptions in the old baseline frame, not extracted material
    centroids. The knee servo mass is retained, including when prints shrink.
    Printed part masses should be replaced by slicer/scale measurements.
    """
    h=np.array(kin.P['hip']);k=np.array(kin.P['knee']);f=np.array(kin.CONTACT)
    specs=[('upper_print','upper',h+.50*(k-h)),
           ('lower_print','lower',k+.45*(f-k)),
           ('knee_servo_and_horn','lower',k-.08*(f-k)),
           ('foot','lower',f)]
    dt=row['times'][1]-row['times'][0]
    points=[]
    for name,section,p in specs:
        pos=np.array([kin.transform(p.tolist(),q.tolist(),section) for q in row['q']])/1000
        acceleration=np.gradient(np.gradient(pos,dt,axis=0),dt,axis=0)
        force=(masses_g[name]/1000)*(acceleration+np.array((0,0,G)))
        points.append((name,section,pos,force))
    moments=np.zeros_like(row['q'])
    for j,q in enumerate(row['q']):
        roll=math.radians(q[2]);axis_y=np.array((0,math.cos(roll),math.sin(roll)))
        origins=[np.array(kin.transform(kin.P['hip'],q.tolist(),'upper'))/1000,
                 np.array(kin.transform(kin.P['knee'],q.tolist(),'upper'))/1000,
                 (np.array(kin.P['roll'])+np.array(kin.OFF))/1000]
        axes=(axis_y,axis_y,np.array((1,0,0)))
        for name,section,pos,force in points:
            for i,(origin,axis) in enumerate(zip(origins,axes)):
                if i==1 and section=='upper':continue
                moments[j,i]+=np.dot(np.cross(pos[j]-origin,force[j]),axis)/(G*.01)
    return moments


def evaluate(mass, speed, height_drop, masses_g):
    cycle,swing_time,rows=sample_path(speed,height_drop)
    contact_peak=np.zeros(3);velocity_peak=np.zeros(3);swing_peak=np.zeros(3)
    inertia_peak=np.zeros(3);stance_util=0;combined_stance_util=0;swing_util=0
    swing_mass_double_util=0;angle_min=np.full(3,np.inf);angle_max=-angle_min
    for row in rows:
        dynamic=point_mass_dynamics(row,masses_g)
        in_cycle=row['use'];swing_mask=in_cycle&row['swing'];stance_mask=in_cycle&~row['swing']
        torques=np.zeros_like(row['q'])
        for j in np.flatnonzero(stance_mask):
            q=row['q'][j];target=row['target'][j]
            roll=math.radians(q[2]);axis_y=np.array((0,math.cos(roll),math.sin(roll)))
            origins=[kin.transform(kin.P['hip'],q.tolist(),'upper'),
                     kin.transform(kin.P['knee'],q.tolist(),'upper'),
                     np.array(kin.P['roll'])+np.array(kin.OFF)]
            axes=(axis_y,axis_y,np.array((1,0,0)))
            # Conservative assumed contact: half the body force, with 25%
            # vertical allowance and 9 mm moment-arm allowance per joint.
            loaded_kgf=mass*.5*1.25
            for i,(origin,axis) in enumerate(zip(origins,axes)):
                moment=np.cross(target-np.array(origin),[0,0,loaded_kgf])
                torques[j,i]=abs(np.dot(moment,axis))/10+loaded_kgf*.9
        abs_v=abs(row['velocity'])
        contact_peak=np.maximum(contact_peak,torques[stance_mask].max(axis=0))
        velocity_peak=np.maximum(velocity_peak,abs_v[stance_mask].max(axis=0))
        swing_peak=np.maximum(swing_peak,abs_v[swing_mask].max(axis=0))
        inertia_peak=np.maximum(inertia_peak,abs(dynamic[swing_mask]).max(axis=0))
        stance_util=max(stance_util,float((abs_v[stance_mask]/NO_LOAD+torques[stance_mask]/STALL).max()))
        # Absolute addition is an envelope, not a signed inverse-dynamics
        # solution; total-body contact force plus link gravity can overcount.
        combined_stance_util=max(combined_stance_util,float((abs_v[stance_mask]/NO_LOAD+(torques[stance_mask]+abs(dynamic[stance_mask]))/STALL).max()))
        swing_util=max(swing_util,float((abs_v[swing_mask]/NO_LOAD+abs(dynamic[swing_mask])/STALL).max()))
        swing_mass_double_util=max(swing_mass_double_util,float((abs_v[swing_mask]/NO_LOAD+2*abs(dynamic[swing_mask])/STALL).max()))
        angle_min=np.minimum(angle_min,row['q'][in_cycle].min(axis=0));angle_max=np.maximum(angle_max,row['q'][in_cycle].max(axis=0))
    return {'mass_kg':mass,'speed_m_s':speed,'stride_world_mm':80,'cycle_s':cycle,
            'swing_s':swing_time,'body_lowering_mm':height_drop,
            'contact_torque_peak_kgfcm':dict(zip(JOINTS,contact_peak.tolist())),
            'stance_speed_peak_deg_s':dict(zip(JOINTS,velocity_peak.tolist())),
            'swing_speed_peak_deg_s':dict(zip(JOINTS,swing_peak.tolist())),
            'swing_lumped_gravity_inertia_peak_kgfcm':dict(zip(JOINTS,inertia_peak.tolist())),
            'contact_only_stance_curve_utilization':stance_util,
            'contact_plus_absolute_leg_allowance_utilization':combined_stance_util,
            'swing_lumped_mass_curve_utilization':swing_util,
            'swing_double_lumped_mass_curve_utilization':swing_mass_double_util,
            'sampled_geometric_angle_min_deg':angle_min.tolist(),
            'sampled_geometric_angle_max_deg':angle_max.tolist(),
            'max_ik_residual_mm':max(r['residual'] for r in rows)}


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--mass',type=float,default=2.0805541698242793)
    ap.add_argument('--printed-total-g',type=float,default=522.554169824279)
    ap.add_argument('--upper-print-g',type=float,default=20.909997443941517)
    ap.add_argument('--lower-print-g',type=float,default=25.136519760973783)
    ap.add_argument('--foot-g',type=float,default=5.057602882448478)
    args=ap.parse_args()
    masses={'upper_print':args.upper_print_g,'lower_print':args.lower_print_g,
            'knee_servo_and_horn':57.5,'foot':args.foot_g}
    rows=[evaluate(args.mass,v,0,masses) for v in (.10,.15,.20,.25)]
    rows += [evaluate(args.mass,.20,h,masses) for h in (10,20)]
    result={'revision':'RevG candidate gait screen','mass_inputs_g':masses,
      'actuator_assumptions':{'stall_kgfcm_at_6V':STALL,'no_load_deg_s':NO_LOAD,
        'torque_speed_model':'Assumed linear relation, not measured on the actual units.'},
      'hardware_mass_budget_g':{'minimum':1375,'central':1558,'maximum':1765},
      'printed_mass_estimate_g':args.printed_total_g,
      'central_whole_robot_mass_estimate_g':1558+args.printed_total_g,
      'rows':rows,
      'limitations':[
        'A screen of prescribed kinematics and assumed forces, not dynamic balance or a feasible-contact solution.',
        'Two diagonal point contacts with constant body velocity do not balance the torso throughout stance.',
        'Lumped component centres and printed masses are assumed. No component rotational inertias or measured motor response.',
        'Double lumped mass is a sensitivity case, not a proven upper bound on actual inertia.',
        'Contact-plus-leg moment sum is an absolute allowance and can overcount some gravity contributions.',
        'No thermal, power-supply, friction, compliance, foot impact, hardware clearance or durability validation.'],
      'test_ladder':[
        'Weigh components, calibrate each servo and verify the printed horn/servo mounts first.',
        'Bench one complete leg at real supply voltage through the candidate motions; measure response, current and temperature.',
        'Four-feet-supported slow 50 mm crouch/rise, then 100 mm only after clearance and load tests.',
        'Supported slow crawl and IMU stabilization; a numerical trot screen is not permission to run an unbalanced trajectory.',
        'Develop a balanced trot at 0.10 m/s, then evaluate 0.15 and 0.20 m/s from measured evidence.',
        'Treat 0.25 m/s as an optional later experiment; increase only when joint tracking, supply and thermal margins support it.']}
    portable=(Path(__file__).resolve().parent/'speed_legs.py').exists()
    out=ROOT/'Regenerated/Actuator_screen.json' if portable else ROOT/'work/revg_gait_screen.json'
    out.parent.mkdir(parents=True,exist_ok=True)
    out.write_text(json.dumps(result,indent=2)+'\n')
    for r in rows:
        print(r['speed_m_s'],r['body_lowering_mm'], 'swing',round(max(r['swing_speed_peak_deg_s'].values()),1),
              'contact',round(max(r['contact_torque_peak_kgfcm'].values()),2),
              'stanceU',round(r['contact_plus_absolute_leg_allowance_utilization'],3),
              'swingU',round(r['swing_lumped_mass_curve_utilization'],3),
              'doubleU',round(r['swing_double_lumped_mass_curve_utilization'],3),flush=True)
    print(out)


if __name__=='__main__':main()
