#!/usr/bin/env python3
"""Source-time aligned physical evaluation; no ROS/control interfaces."""
import argparse,json,csv,bisect,xml.etree.ElementTree as E
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as R
from analyze_stage3_placement import fk
from stage3_evidence_time import source_sim
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('session',type=Path);p.add_argument('--output-dir',required=True,type=Path);a=p.parse_args();session=a.session.resolve();out=a.output_dir.resolve();assert session.is_relative_to(ROOT) and out.is_relative_to(ROOT);out.mkdir(parents=True,exist_ok=True)
load=lambda n:json.loads((session/(n+'.json')).read_text())
clock=np.array(load('clock'));feedback=load('feedback');ft=[x['wall'] for x in feedback];arm=load('controller_states');at=[x['wall'] for x in arm];grip=load('gripper_states');gt=[x['wall'] for x in grip];urdf=E.parse(session/'robot.urdf').getroot();rows=[]
def nearest(seq,times,t):
 i=bisect.bisect_left(times,t);return seq[min([max(0,i-1),min(i,len(seq)-1)],key=lambda k:abs(times[k]-t))]
arm_stamps=np.array([x['msg']['header']['stamp']['sec']+x['msg']['header']['stamp']['nanosec']*1e-9 for x in arm]);arm_positions=np.array([x['msg']['feedback']['positions'] for x in arm]);grip_stamps=np.array([x['msg']['header']['stamp']['sec']+x['msg']['header']['stamp']['nanosec']*1e-9 for x in grip]);grip_positions=np.array([x['msg']['feedback']['positions'] for x in grip])
poses=load('poses_ground_truth');stamps=np.array([source_sim(x) if source_sim(x) is not None else np.interp(x['wall'],clock[:,0],clock[:,1]) for x in poses]);walls=np.interp(stamps,clock[:,1],clock[:,0])
for packet,sim,wall in zip(poses,stamps,walls):
 if not arm or not grip:continue
 entities={x['name']:x for x in packet['data']}
 if not {'workpiece','mobile_manipulator'}<=entities.keys():continue
 b=entities['mobile_manipulator'];obj=entities['workpiece'];q=b['orientation'];base=np.eye(4);base[:3,:3]=R.from_quat([q.get(k,0 if k!='w' else 1) for k in ['x','y','z','w']]).as_matrix();base[:3,3]=[b['position'][k] for k in ['x','y','z']];m=arm[0]['msg'];positions=[float(np.interp(sim,arm_stamps,arm_positions[:,j])) for j in range(arm_positions.shape[1])];tool=base@fk(urdf,dict(zip(m['joint_names'],positions)));q=obj['orientation'];rot=R.from_quat([q.get(k,0 if k!='w' else 1) for k in ['x','y','z','w']]).as_matrix();point=np.linalg.inv(tool)@np.array([*[obj['position'][k] for k in ['x','y','z']],1]);axis=tool[:3,:3].T@rot[:,2];gm=grip[0]['msg'];positions=[float(np.interp(sim,grip_stamps,grip_positions[:,j])) for j in range(grip_positions.shape[1])];v=dict(zip(gm['joint_names'],positions));l,r=v['finger_left_joint'],v['finger_right_joint'];idx=bisect.bisect_right(ft,wall)-1;step=feedback[idx]['msg']['current_step'] if idx>=0 else 'INITIAL';tilt=float(np.degrees(np.arccos(np.clip(abs(rot[2,2]),0,1))));bottom=obj['position']['z']-.2*abs(rot[2,2])-.03*np.sqrt(max(0,1-rot[2,2]**2));rows.append(dict(sim=float(sim),wall=float(wall),step=step,tilt_deg=tilt,relative_axis_error_deg=float(np.degrees(np.arccos(np.clip(abs(axis[0]),0,1)))),relative_x=point[0],relative_y=point[1],relative_z=point[2],finger_center=(l-r)/2,model_lateral_error=point[1]-(l-r)/2,gap=.01+l+r,left=l,right=r,bottom=bottom,axis_tool_x=axis[0],axis_tool_y=axis[1],axis_tool_z=axis[2],half_extent_jaw=.2*abs(axis[1])+.03*np.sqrt(max(0,1-axis[1]**2)),full_open_min_clearance=(.005+(l+r)/2+(.06-max(l,r)))-abs(point[1]-(l-r)/2)-(.2*abs(axis[1])+.03*np.sqrt(max(0,1-axis[1]**2)))))
with (out/'alignment_timeseries.csv').open('w') as f:
 w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
summary=[]
for step in dict.fromkeys(x['step'] for x in rows):
 values=[x for x in rows if x['step']==step];last=values[-1];summary.append(dict(step=step,sim_start=values[0]['sim'],sim_end=last['sim'],tilt_max_deg=max(x['tilt_deg'] for x in values),last=last))
(out/'alignment_phases.json').write_text(json.dumps(summary,indent=2));print(json.dumps([{k:v for k,v in x.items() if k!='last'}|{'last_tilt':x['last']['tilt_deg'],'last_center_mm':x['last']['finger_center']*1000,'last_model_error_mm':x['last']['model_lateral_error']*1000} for x in summary],indent=2))
