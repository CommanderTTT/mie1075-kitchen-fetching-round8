#!/usr/bin/env python3
"""Independent truth evaluation at recorded TF source timestamps; no runtime control."""
import os,json,csv,bisect,math,xml.etree.ElementTree as E
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
from analyze_stage3_placement import fk
from stage3_evidence_time import source_sim
R=Path(__file__).resolve().parents[1];out=R/'docs/verification/stage4/overnight_reliability_speed/relative_motion';out.mkdir(exist_ok=False);os.environ.setdefault('MPLCONFIGDIR',str(R/'log/stage4/matplotlib'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
sessions={'success_B_B': 'session_20261026_201101_952123', 'tipping_A_A': 'session_20261026_201704_072761', 'contact_B_A': 'session_20261026_203057_243306', 'upper_arm_contact': 'session_20261026_211705_217712', 'near_static_limit_success': 'session_20261026_224424_782533', 'stage3_success': 'session_20261024_223355_987080'}
def quat(p):return [p.get(k,1 if k=='w' else 0) for k in ['x','y','z','w']]
def angle(a,b):return float(np.degrees(np.arccos(np.clip(abs(np.dot(a,b)),-1,1))))
def tilt(v):return float(np.degrees(np.arccos(np.clip(abs(v[2]),0,1))))
def bracket(ts,t):
 i=int(np.searchsorted(ts,t));i=min(max(i,1),len(ts)-1);return i-1,i
all_rows=[];summaries=[];phase_rows=[];contact_rows=[];scene_rows=[];fig,axs=plt.subplots(3,1,figsize=(10,10),sharex=True)
for label,name in sessions.items():
 s=R/'log/grasp_stage3/runtime'/name;load=lambda f:json.loads((s/(f+'.json')).read_text());clock=np.array(load('clock'));feedback=load('feedback');ft=[x['wall'] for x in feedback];arm=load('controller_states');grip=load('gripper_states');urdf=E.parse(s/'robot.urdf').getroot()
 at=np.array([x['msg']['header']['stamp']['sec']+x['msg']['header']['stamp']['nanosec']*1e-9 for x in arm]);ap=np.array([x['msg']['feedback']['positions'] for x in arm]);gt=np.array([x['msg']['header']['stamp']['sec']+x['msg']['header']['stamp']['nanosec']*1e-9 for x in grip]);gp=np.array([x['msg']['feedback']['positions'] for x in grip]);assert np.all(np.diff(at)>=0) and np.all(np.diff(gt)>=0)
 packets=[]
 for p in load('poses_ground_truth'):
  entities={x['name']:x for x in p['data']};t=source_sim(p)
  if t is not None and {'mobile_manipulator','workpiece'}<=entities.keys():packets.append((t,entities))
 # Last record for duplicated source time, explicit monotonic interpolation.
 unique=dict(packets);ts=np.array(sorted(unique));entities=[unique[t] for t in ts];body=np.array([[e['mobile_manipulator']['position'][k] for k in 'xyz'] for e in entities]);obj=np.array([[e['workpiece']['position'][k] for k in 'xyz'] for e in entities]);br=Rotation.from_quat([quat(e['mobile_manipulator']['orientation']) for e in entities]);orr=Rotation.from_quat([quat(e['workpiece']['orientation']) for e in entities]);bs=Slerp(ts,br);obs=Slerp(ts,orr)
 nav=min(x['wall'] for x in feedback if x['msg']['current_step']=='NAVIGATE_TO_PLACE');navsim=float(np.interp(nav,clock[:,0],clock[:,1]));local=[];seen=set()
 for snap in load('tf_snapshots'):
  tf=snap['transforms'].get('base_footprint<-ur5e_tool0')
  if not tf or 'transform' not in tf:continue
  st=tf['header']['stamp'];t=st['sec']+st['nanosec']*1e-9
  if t in seen or not max(ts[0],at[0],gt[0])<=t<=min(ts[-1],at[-1],gt[-1]):continue
  seen.add(t);i,j=bracket(ts,t);ai,aj=bracket(at,t);gi,gj=bracket(gt,t);wall=float(np.interp(t,clock[:,1],clock[:,0]));fi=bisect.bisect_right(ft,wall)-1;step=feedback[fi]['msg']['current_step'] if fi>=0 else 'INITIAL'
  base=np.eye(4);base[:3,:3]=bs(t).as_matrix();base[:3,3]=[np.interp(t,ts,body[:,k]) for k in range(3)];object_position=np.array([np.interp(t,ts,obj[:,k]) for k in range(3)]);axis=obs(t).as_matrix()[:,2];tt=tf['transform'];tool_local=np.eye(4);tool_local[:3,:3]=Rotation.from_quat(quat(tt['rotation'])).as_matrix();tool_local[:3,3]=[tt['translation'][k] for k in 'xyz'];tool=base@tool_local;relative=tool[:3,:3].T@(object_position-tool[:3,3]);relative_axis=tool[:3,:3].T@axis
  positions=[np.interp(t,at,ap[:,k]) for k in range(ap.shape[1])];fk_local=fk(urdf,dict(zip(arm[0]['msg']['joint_names'],positions)));fk_tool=base@fk_local;fk_relative=fk_tool[:3,:3].T@(object_position-fk_tool[:3,3]);near=int(np.argmin(abs(at-t)));fk_nearest=base@fk(urdf,dict(zip(arm[0]['msg']['joint_names'],ap[near])));near_relative=fk_nearest[:3,:3].T@(object_position-fk_nearest[:3,3]);fingers=dict(zip(grip[0]['msg']['joint_names'],[np.interp(t,gt,gp[:,k]) for k in range(gp.shape[1])]));l=fingers['finger_left_joint'];rr=fingers['finger_right_joint']
  row={'session':label,'sim':t,'seconds_from_transport':t-navsim,'step':step,'tilt_deg':tilt(axis),'base_up_tilt_deg':tilt(base[:3,2]),'tool_x_tilt_deg':tilt(tool[:3,0]),'relative_x':float(relative[0]),'relative_y':float(relative[1]),'relative_z':float(relative[2]),'axis_x':float(relative_axis[0]),'axis_y':float(relative_axis[1]),'axis_z':float(relative_axis[2]),'gripper_center_mm':500*(l-rr),'opening_mm':1000*(.01+l+rr),'jaw_center_error_mm':1000*relative[1]-500*(l-rr),'tf_vs_fk_center_mm':1000*float(np.linalg.norm(relative-fk_relative)),'nearest_vs_interp_center_mm':1000*float(np.linalg.norm(near_relative-fk_relative)),'truth_bracket_ms':1000*(ts[j]-ts[i]),'controller_bracket_ms':1000*(at[aj]-at[ai]),'finger_bracket_ms':1000*(gt[gj]-gt[gi]),'source_stamp_to_capture_sim_ms':1000*(snap['sim']-t)};local.append(row)
 # Reference last sample immediately before navigation (post-lift/retreat).
 reference=max((r for r in local if r['sim']<=navsim),key=lambda r:r['sim']);center=np.array([reference['relative_'+k] for k in 'xyz']);refaxis=np.array([reference['axis_'+k] for k in 'xyz'])
 for r in local:r['center_shift_from_transport_start_mm']=float(np.linalg.norm(np.array([r['relative_'+k] for k in 'xyz'])-center)*1000);r['axis_shift_from_transport_start_deg']=angle(np.array([r['axis_'+k] for k in 'xyz']),refaxis)
 for step in dict.fromkeys(r['step'] for r in local):
  rr=[r for r in local if r['step']==step];last=rr[-1];phase_rows.append({'session':label,'step':step,'samples':len(rr),'sim_start':rr[0]['sim'],'sim_end':last['sim'],'tilt_max_deg':max(r['tilt_deg'] for r in rr),'tilt_last_deg':last['tilt_deg'],'relative_axis_change_max_deg':max(r['axis_shift_from_transport_start_deg'] for r in rr),'relative_axis_change_last_deg':last['axis_shift_from_transport_start_deg'],'center_shift_max_mm':max(r['center_shift_from_transport_start_mm'] for r in rr),'center_shift_last_mm':last['center_shift_from_transport_start_mm'],'jaw_center_error_last_mm':last['jaw_center_error_mm'],'base_tilt_max_deg':max(r['base_up_tilt_deg'] for r in rr),'tool_tilt_max_deg':max(r['tool_x_tilt_deg'] for r in rr),'tf_fk_center_error_p95_mm':float(np.percentile([r['tf_vs_fk_center_mm'] for r in rr],95))})
 transport=[r for r in local if r['step']=='NAVIGATE_TO_PLACE'];interesting=[r for r in transport if r['axis_shift_from_transport_start_deg']>5];first=interesting[0] if interesting else None;cross8=[r for r in transport if r['tilt_deg']>math.degrees(math.atan(.03/.2))]
 summaries.append({'session':label,'raw_session':str(s.relative_to(R)),'method':'Recorded base_footprint<-tool0 TF at its source time; source-time linear truth positions and quaternion SLERP. Independent FK with controller feedback as cross-check. Ground truth evaluation only.','samples':len(local),'transport_reference':reference,'first_transport_relative_rotation_over_5deg':first,'first_transport_tilt_over_static_8_53deg':cross8[0] if cross8 else None,'transport_max_tilt_deg':max(r['tilt_deg'] for r in transport),'transport_max_relative_rotation_deg':max(r['axis_shift_from_transport_start_deg'] for r in transport),'transport_max_center_shift_mm':max(r['center_shift_from_transport_start_mm'] for r in transport),'transport_tf_fk_center_error_p95_mm':float(np.percentile([r['tf_vs_fk_center_mm'] for r in transport],95)),'transport_nearest_interp_center_p95_mm':float(np.percentile([r['nearest_vs_interp_center_mm'] for r in transport],95)),'truth_bracket_p95_ms':float(np.percentile([r['truth_bracket_ms'] for r in local],95)),'controller_bracket_p95_ms':float(np.percentile([r['controller_bracket_ms'] for r in local],95)),'samples_truth_gap_over_150ms':int(sum(r['truth_bracket_ms']>150 for r in local)),'samples_controller_gap_over_150ms':int(sum(r['controller_bracket_ms']>150 for r in local))})
 # Full-rate truth orientation preserves native peaks; TF sampling can miss transients.
 native_tilts=[]
 for t,entity in zip(ts,entities):
  wall=float(np.interp(t,clock[:,1],clock[:,0]));idx=bisect.bisect_right(ft,wall)-1
  if idx>=0 and feedback[idx]['msg']['current_step']=='NAVIGATE_TO_PLACE':native_tilts.append(tilt(Rotation.from_quat(quat(entity['workpiece']['orientation'])).as_matrix()[:,2]))
 summaries[-1]['native_transport_max_tilt_deg']=max(native_tilts)
 # Contact centroids migrate on the surface: not tracked material particles or a slip sensor.
 for packet in load('contacts'):
  t=source_sim(packet)
  if t is None or not ts[0]<=t<=ts[-1]:continue
  wall=float(np.interp(t,clock[:,1],clock[:,0]));idx=bisect.bisect_right(ft,wall)-1;step=feedback[idx]['msg']['current_step'] if idx>=0 else 'INITIAL'
  if step not in ['CLOSE','GRIP_ALIGN','LIFT','RETREAT','NAVIGATE_TO_PLACE','PRECISION_DOCK']:continue
  center=np.array([np.interp(t,ts,obj[:,k]) for k in range(3)]);axis=obs(t).as_matrix()[:,2];height={}
  for side in ['left','right']:
   points=[]
   for c in packet['data'].get('contact',[]):
    names=c.get('collision1',{}).get('name','')+' '+c.get('collision2',{}).get('name','')
    if 'workpiece' in names and 'finger_'+side in names:points.extend([[p.get(k,0.) for k in 'xyz'] for p in c.get('position',[])])
   if points:height[side]=1000*float(np.dot(np.mean(points,axis=0)-center,axis))
  if len(height)==2:contact_rows.append({'session':label,'sim':float(t),'step':step,'left_contact_height_mm':height['left'],'right_contact_height_mm':height['right'],'axial_patch_difference_mm':height['left']-height['right']})
 for file in sorted(s.glob('planning_scene_*.json')):
  scene=json.loads(file.read_text());at_scene=scene['sim'];closest=min(local,key=lambda r:abs(r['sim']-at_scene));actual=np.array([closest['relative_'+k] for k in 'xyz']);axis=np.array([closest['axis_'+k] for k in 'xyz'])
  for attachment in scene['response']['scene']['robot_state'].get('attached_collision_objects',[]):
   co=attachment['object']
   if co['id']!='target_payload' or co['header']['frame_id']!='ur5e_tool0':continue
   pose=co['pose'];rot=Rotation.from_quat(quat(pose['orientation'])).as_matrix();pos=np.array([pose['position'][k] for k in 'xyz']);pp=co['primitive_poses'][0];rot_p=Rotation.from_quat(quat(pp['orientation'])).as_matrix();model_center=pos+rot@np.array([pp['position'][k] for k in 'xyz']);model_axis=(rot@rot_p)[:,2]
   scene_rows.append({'session':label,'phase':file.stem.replace('planning_scene_',''),'snapshot_sim':at_scene,'closest_tf_delta_sim_ms':1000*(closest['sim']-at_scene),'model_vs_truth_center_mm':float(np.linalg.norm(model_center-actual)*1000),'model_vs_truth_axis_deg':angle(model_axis,axis),'cap_center_displacement_max_mm':float(1000*max(np.linalg.norm(model_center+sign*.2*model_axis-actual-sign*.2*axis*(1 if np.dot(axis,model_axis)>=0 else -1)) for sign in [-1,1])),'primitive_dimensions':co['primitives'][0]['dimensions'],'joint_state_scene_stamp_zero':scene['response']['scene']['robot_state']['joint_state']['header']['stamp']=={'sec':0,'nanosec':0},'timing_note':'Asynchronous scene snapshot; aggregate joint header zero. Closest recorded source-time TF/truth, not an exact atomic state.'})
 for ax,key in zip(axs,['tilt_deg','axis_shift_from_transport_start_deg','center_shift_from_transport_start_mm']):ax.plot([r['seconds_from_transport'] for r in transport],[r[key] for r in transport],label=label)
 all_rows.extend(local)
for name,rows in [('relative_motion_timeseries.csv',all_rows),('relative_motion_phases.csv',phase_rows),('contact_patch_timeseries.csv',contact_rows),('attached_model_comparison.csv',scene_rows)]:
 with (out/name).open('w') as f:w=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n');w.writeheader();w.writerows(rows)
(out/'attached_model_comparison.json').write_text(json.dumps(scene_rows,indent=2)+'\n')
contact_summary=[]
for label in sessions:
 for step in sorted({r['step'] for r in contact_rows if r['session']==label}):
  rr=[r for r in contact_rows if r['session']==label and r['step']==step];contact_summary.append({'session':label,'step':step,'samples':len(rr),'median_left_height_mm':float(np.median([r['left_contact_height_mm'] for r in rr])),'median_right_height_mm':float(np.median([r['right_contact_height_mm'] for r in rr])),'median_patch_height_difference_mm':float(np.median([r['axial_patch_difference_mm'] for r in rr]))})
(out/'contact_patch_summary.json').write_text(json.dumps(contact_summary,indent=2)+'\n')
pivots=[]
for summary in summaries:
 label=summary['session'];c=next(x for x in contact_summary if x['session']==label and x['step']=='GRIP_ALIGN');height=.0005*(c['median_left_height_mm']+c['median_right_height_mm']);ref=summary['transport_reference'];proxy=np.array([ref['relative_'+k] for k in 'xyz'])+height*np.array([ref['axis_'+k] for k in 'xyz']);rr=[r for r in all_rows if r['session']==label and r['step']=='NAVIGATE_TO_PLACE'];delta=[float(np.linalg.norm(np.array([r['relative_'+k] for k in 'xyz'])+height*np.array([r['axis_'+k] for k in 'xyz'])-proxy)*1000) for r in rr];pivots.append({'session':label,'initial_contact_height_m':height,'proxy_material_point_motion_max_mm':max(delta),'proxy_motion_end_mm':delta[-1],'center_motion_max_mm':summary['transport_max_center_shift_mm'],'interpretation':'Proxy axial point, not tracked material feature; residual includes contact migration and possible sliding. Not a direct slip measurement.'})
(out/'pivot_proxy_diagnostic.json').write_text(json.dumps(pivots,indent=2)+'\n')

(out/'relative_motion_summary.json').write_text(json.dumps(summaries,indent=2)+'\n')
for ax,label in zip(axs,['World cylinder tilt (deg)','Axis rotation relative to tool (deg)','Center shift relative to tool (mm)']):ax.set_ylabel(label);ax.grid(alpha=.2);ax.legend(fontsize=8)
axs[-1].set_xlabel('Simulation seconds from transport start; no phase-time normalization');fig.suptitle('Recorded source-time TF + independently interpolated Gazebo evaluation poses');fig.tight_layout();fig.savefig(out/'transport_relative_motion.png',dpi=160);plt.close(fig)
print(json.dumps([{k:v for k,v in x.items() if k not in ['transport_reference','first_transport_relative_rotation_over_5deg','first_transport_tilt_over_static_8_53deg']} for x in summaries],indent=2))
