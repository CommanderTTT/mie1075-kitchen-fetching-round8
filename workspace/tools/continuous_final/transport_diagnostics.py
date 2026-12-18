#!/usr/bin/env python3
"""Independent saved-state analysis: actual payload vs recorded planned attachment.
No simulator-truth input is ever published or imported by the runtime node.
"""
import argparse,json,bisect,math,csv,yaml,concurrent.futures
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
from scipy.signal import savgol_filter
R=Path(__file__).resolve().parents[2]
def matrix(v,tf=False):
 t=np.eye(4);p=v['translation' if tf else 'position'];q=v['rotation' if tf else 'orientation'];t[:3,3]=[p.get(k,0.) for k in 'xyz'];t[:3,:3]=Rotation.from_quat([q.get(k,1. if k=='w' else 0.) for k in ['x','y','z','w']]).as_matrix();return t
def analyze(trial,output):
 raw=Path(json.load(open(trial/'session.json'))['session']);E=[json.loads(x) for x in (raw/'continuous_events.jsonl').read_text().splitlines()];P=[json.loads(x) for x in (raw/'continuous_journal/poses.jsonl').read_text().splitlines()];F=[json.loads(x) for x in (raw/'continuous_journal/tf_snapshots.jsonl').read_text().splitlines()];O=[json.loads(x) for x in (raw/'continuous_journal/odom.jsonl').read_text().splitlines()];accept=json.load(open(trial/'physical_acceptance_v2.json'));start=next(e['sim'] for e in E if e.get('active_class')=='mustard_bottle' and e.get('step')=='LOADED_PICKUP_CLEARANCE');end=accept['per_object']['mustard_bottle']['measurements']['opening_first_measured_sim'];attachment=None
 for file in sorted(raw.glob('native_check_*_scene.yaml')):
  scene=yaml.safe_load(file.read_text())
  for obj in scene['robot_state']['attached_collision_objects']:
   if obj['object']['id']=='payload_mustard_bottle':attachment=obj['object'];attachment_source=str(file);break
  if attachment:break
 assert attachment is not None;nominal=matrix(attachment['pose']);times=np.array([v['source_sim'] for v in P]);objects={c:[next(o for o in row['poses'] if o['name']==c) for row in P] for c in ['mobile_manipulator','mustard_bottle']}
 def interp(c,t):
  i=bisect.bisect_left(times,t)
  if i==0 or i==len(P) or times[i]-times[i-1]>.12:return None
  u=(t-times[i-1])/(times[i]-times[i-1]);a=matrix(objects[c][i-1]);b=matrix(objects[c][i]);m=np.eye(4);m[:3,3]=(1-u)*a[:3,3]+u*b[:3,3];m[:3,:3]=Slerp([0.,1.],Rotation.from_matrix([a[:3,:3],b[:3,:3]]))([u]).as_matrix()[0];return m
 od=[]
 for row in O:
  m=row['msg'];st=m['header']['stamp'];t=st['sec']+st['nanosec']*1e-9
  if start-1<=t<=end+1:od.append((t,m['twist']['twist']['linear']['x'],m['twist']['twist']['angular']['z']))
 od=np.array(od);od=od[np.r_[True,np.diff(od[:,0])>0]];step_times=[e['sim'] for e in E];rows=[];reference=None
 # Sample actual primitive surfaces, then test containment in the recorded padded model.
 vertices=[]
 for primitive,pose in zip(attachment['primitives'],attachment['primitive_poses']):
  h,rad=primitive['dimensions'];T=matrix(pose)
  for z in [-h/2,h/2]:
   for angle in np.linspace(0,2*np.pi,48,endpoint=False):vertices.append((T@np.array([rad*np.cos(angle),rad*np.sin(angle),z,1.]))[:3])
 vertices=np.array(vertices)
 def analytic_margin(error,axial):
  margins=[]
  for shape,pose in zip(attachment['primitives'],attachment['primitive_poses']):
   nominal_part=matrix(pose);actual_part=error@nominal_part;delta=actual_part[:3,3]-nominal_part[:3,3];axis=actual_part[:3,2];h,rad=shape['dimensions'];sin=float(np.linalg.norm(axis[:2]));radial=.020-np.linalg.norm(delta[:2])-h/2*sin;vertical=h/2+axial-(abs(delta[2])+h/2*abs(axis[2])+rad*sin);margins.append(min(float(radial),float(vertical)))
  return min(margins)
 def covered(points,axial):
  inside=np.zeros(len(points),dtype=bool)
  for shape,pose in zip(attachment['primitives'],attachment['primitive_poses']):
   local=(np.linalg.inv(matrix(pose))@np.c_[points,np.ones(len(points))].T).T[:,:3];h,rad=shape['dimensions'];inside|=(np.linalg.norm(local[:,:2],axis=1)<=rad+.020+1e-8)&(abs(local[:,2])<=h/2+axial+1e-8)
  return bool(inside.all())
 for row in F:
  f=row['transforms'].get('base_footprint<-ur5e_tool0')
  if not f:continue
  st=f['header']['stamp'];t=st['sec']+st['nanosec']*1e-9
  if not start<=t<end:continue
  base=interp('mobile_manipulator',t);obj=interp('mustard_bottle',t)
  if base is None or obj is None:continue
  tool=base@matrix(f['transform'],True);relative=np.linalg.inv(tool)@obj
  if reference is None:reference=relative.copy()
  axis=lambda a,b:math.degrees(math.acos(float(np.clip(np.dot(a,b),-1,1))))
  model_error=np.linalg.inv(nominal)@relative;points=(model_error@np.c_[vertices,np.ones(len(vertices))].T).T[:,:3];physical_base_points=(np.linalg.inv(base)@obj@np.c_[vertices,np.ones(len(vertices))].T).T[:,:3]
  j=max(0,bisect.bisect_right(step_times,t)-1);event=E[j];i=np.argmin(abs(od[:,0]-t));r={'sim':t,'phase':event.get('phase',''),'step':event.get('step',''),'object_world_tilt_deg':axis(obj[:3,2],[0,0,1]),'tool_world_axis_tilt_deg':axis(tool[:3,2],[0,0,1]),'nominal_object_world_tilt_deg':axis((tool@nominal)[:3,2],[0,0,1]),'relative_axis_from_lift_deg':axis(relative[:3,2],reference[:3,2]),'relative_center_from_lift_m':float(np.linalg.norm(relative[:3,3]-reference[:3,3])),'axis_error_from_runtime_model_deg':axis(relative[:3,2],nominal[:3,2]),'center_error_from_runtime_model_m':float(np.linalg.norm(relative[:3,3]-nominal[:3,3])),'existing_20radial_5axial_model_covers_sampled_surfaces':covered(points,.005),'proposed_20radial_10axial_covers_sampled_surfaces':covered(points,.010),'analytic_20radial_5axial_margin_m':analytic_margin(model_error,.005),'analytic_20radial_10axial_margin_m':analytic_margin(model_error,.010),'base_linear_velocity':float(od[i,1]),'base_angular_velocity':float(od[i,2]),'base_points_x_min':float(physical_base_points[:,0].min()),'base_points_x_max':float(physical_base_points[:,0].max()),'base_points_y_min':float(physical_base_points[:,1].min()),'base_points_y_max':float(physical_base_points[:,1].max())};rows.append(r)
 t=np.array([r['sim'] for r in rows]);v=np.interp(t,od[:,0],od[:,1]);w=np.interp(t,od[:,0],od[:,2]);window=min(7,len(t)//2*2-1);vs=savgol_filter(v,window,2);ws=savgol_filter(w,window,2)
 for i,r in enumerate(rows):r['base_linear_accel_smoothed']=float(np.gradient(vs,t)[i]);r['base_angular_accel_smoothed']=float(np.gradient(ws,t)[i])
 output.mkdir(parents=True,exist_ok=True)
 with (output/(trial.name+'_samples.csv')).open('w') as f:writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
 peak=max(rows,key=lambda r:r['object_world_tilt_deg']);onset=next((r for r in rows if r['relative_axis_from_lift_deg']>3),None);summary={'trial':trial.name,'raw':str(raw),'attachment_source':attachment_source,'samples':len(rows),'peak_world_tilt':peak,'first_sample_relative_axis_gt3deg':onset,'maximum_relative_from_lift_deg':max(r['relative_axis_from_lift_deg'] for r in rows),'maximum_runtime_model_axis_error_deg':max(r['axis_error_from_runtime_model_deg'] for r in rows),'maximum_runtime_model_center_error_m':max(r['center_error_from_runtime_model_m'] for r in rows),'existing_padded_model_uncovered_samples':sum(not r['existing_20radial_5axial_model_covers_sampled_surfaces'] for r in rows),'minimum_analytic_20_5_margin_m':min(r['analytic_20radial_5axial_margin_m'] for r in rows),'minimum_analytic_20_10_margin_m':min(r['analytic_20radial_10axial_margin_m'] for r in rows),'base_frame_payload_bounds':{k:float((min if 'min' in k else max)(r[k] for r in rows)) for k in ['base_points_x_min','base_points_x_max','base_points_y_min','base_points_y_max']},'scope':'independent diagnosis only; model containment sampled48points/cylinder/end. Tool world uses physical base + actual jointFK at timestamp; smoothing7TF samples for acceleration, correlation not causality. Full nominal attachment read from runtime saved planning scene; no truth runtime correction.'};(output/(trial.name+'_summary.json')).write_text(json.dumps(summary,indent=2));return summary
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--trial',type=Path,action='append',required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
 with concurrent.futures.ProcessPoolExecutor(max_workers=min(4,len(a.trial))) as pool:results=list(pool.map(analyze,a.trial,[a.output]*len(a.trial)))
 print(json.dumps(results,indent=2))
