#!/usr/bin/env python3
"""Saved-only geometry oracle. Never publishes targets or robot commands."""
import argparse,json,math,xml.etree.ElementTree as E
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as R
from scipy.optimize import minimize
from analyze_stage3_placement import fk
from stage3_evidence_time import source_sim
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('session',type=Path);p.add_argument('--output-dir',required=True,type=Path);a=p.parse_args();session=a.session.resolve();out=a.output_dir.resolve();assert session.is_relative_to(ROOT) and out.is_relative_to(ROOT);out.mkdir(parents=True,exist_ok=True)
load=lambda n:json.loads((session/(n+'.json')).read_text())
end=load('outcome')['finished_wall'];clock=np.array(load('clock'));sim=np.interp(end,clock[:,0],clock[:,1]);raw=min(load('poses_ground_truth'),key=lambda x:abs(source_sim(x)-sim));base=next(x for x in raw['data'] if x['name']=='mobile_manipulator');obj=next(x for x in raw['data'] if x['name']=='workpiece');arm=min(load('controller_states'),key=lambda x:abs(x['wall']-end))['msg'];grip=min(load('gripper_states'),key=lambda x:abs(x['wall']-end))['msg'];v=dict(zip(grip['joint_names'],grip['feedback']['positions']));l,r=v['finger_left_joint'],v['finger_right_joint']
def transform(body):
 t=np.eye(4);t[:3,3]=[body['position'][k] for k in ['x','y','z']];q=body['orientation'];t[:3,:3]=R.from_quat([q.get(k,0 if k!='w' else 1) for k in ['x','y','z','w']]).as_matrix();return t
urdf=E.parse(session/'robot.urdf').getroot();tool=transform(base)@fk(urdf,dict(zip(arm['joint_names'],arm['feedback']['positions'])));actual=np.linalg.inv(tool)@transform(obj);tilt=math.acos(abs(transform(obj)[2,2]));dimensions=E.parse(ROOT/'src/mobile_manipulator_gazebo/worlds/kitchen_stage1.sdf').find("world/model[@name='workpiece']/link/collision/geometry/cylinder");radius=float(dimensions.findtext('radius'));height=float(dimensions.findtext('length'))
scene=load('planning_scene_VERIFY_HIGH_PAYLOAD')['response']['scene'];body=scene['robot_state']['attached_collision_objects'][0]['object'];model=np.array([body['pose']['position'][k] for k in ['x','y','z']]);distances=[]
for name,sign in [('left',1),('right',-1)]:
 center=np.array([0,sign*.07,.03]);lo=center-np.array([.01,.005,.06]);hi=center+np.array([.01,.005,.06])
 def objective(u):
  point=actual[:3,:3]@u+actual[:3,3];d=point-np.clip(point,lo,hi);return d@d
 best=min([minimize(objective,[0,0,z],bounds=[(-radius,radius),(-radius,radius),(-height/2,height/2)],constraints=[{'type':'ineq','fun':lambda u:radius**2-u[0]**2-u[1]**2}],method='SLSQP',options={'ftol':1e-15,'maxiter':200}) for z in [-height/2,0,height/2]],key=lambda x:x.fun);distances.append(dict(finger=name,distance_m=math.sqrt(best.fun),converged=bool(best.success)))
report=dict(evaluation_only=True,source_sim_seconds=source_sim(raw),action_result_sim_seconds=float(sim),physical_radius_m=radius,physical_height_m=height,moveit_dimensions=body['primitives'][0]['dimensions'],finger_collisions={name:urdf.find("link[@name='finger_"+name+"']/collision/geometry/box").get('size') for name in ['left','right']},joint_limits={name:urdf.find("joint[@name='finger_"+name+"_joint']/limit").attrib for name in ['left','right']},left_actual_m=l,right_actual_m=r,centre_tool_y_m=(l-r)/2,held_gap_m=.01+l+r,max_preserving_gap_m=.13-abs(l-r),full_independent_gap_m=.13,actual_tilt_deg=math.degrees(tilt),actual_pose_tool=actual.tolist(),nominal_centre_tool=model.tolist(),centre_model_error_tool_m=(actual[:3,3]-model).tolist(),full_open_distances=distances,static_tipping_angle_deg=math.degrees(math.atan(radius/(height/2))),tilted_slab_width_approx_m=2*radius/math.cos(tilt)+.02*math.tan(tilt),runtime_control_truth_used=False)
(out/'geometry_reproduction.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps({k:v for k,v in report.items() if k not in ['actual_pose_tool','joint_limits','finger_collisions']},indent=2))
