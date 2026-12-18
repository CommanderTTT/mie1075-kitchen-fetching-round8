#!/usr/bin/env python3
"""Saved stationary scans -> coarse proposal, then independent truth evaluation.
Diagnostic data, not an untouched test set. No commands or ROS nodes.
"""
import os
os.environ.setdefault('OPENBLAS_NUM_THREADS','1')
import json,types,sys,concurrent.futures,math,argparse,datetime
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'src/perception_stage2'))
from perception_stage2.checkpoint_geometry import propose_checkpoint
from perception_stage2.docking import Docking,transform
D=R/'docs/verification/three_object_completion_20261028';parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,default=D/('checkpoint_replay_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S')));args=parser.parse_args();out=args.output.resolve();assert out.is_relative_to(D);out.mkdir(exist_ok=False);boxes=json.load(open(R/'src/mobile_manipulator_gazebo/config/kitchen_scene.json'))['boxes'];segments=[]
for b in boxes:
 x,y,z=b['center'];sx,sy,sz=b['size']
 if not z-sz/2<=.352<=z+sz/2:continue
 x0,x1,y0,y1=x-sx/2,x+sx/2,y-sy/2,y+sy/2;segments.extend([[[x0,y0],[x1,y0]],[[x1,y0],[x1,y1]],[[x1,y1],[x0,y1]],[[x0,y1],[x0,y0]]])
s=np.array(segments);starts=s[:,0];delta=s[:,1]-starts;lens=(delta*delta).sum(1);dummy=types.SimpleNamespace(boxes=boxes,get_parameter=lambda name:types.SimpleNamespace(value=True))
cases=[('F04_failed_checkpoint','session_20261028_040816_018249',[0,2.5,0]),('N04_passed_checkpoint','session_20261028_035946_544301',[0,2.5,0]),('N05_passed_checkpoint','session_20261028_040358_168985',[0,2.5,0]),('F03_failed_pickup_diagnostic','session_20261028_035414_359210',[4.5,3.18,math.pi/2]),('F07_false_mode_pickup','session_20261028_043839_496648',[4.5,3.18,math.pi/2])]
def stamp(h):return h['sec']+h.get('nanosec',h.get('nsec',0))*1e-9
def run(case):
 name,session,known=case;folder=R/'log/grasp_stage3/runtime'/session;settle=json.load(open(sorted(folder.glob('precision_start_settle_*.json'))[-1 if name=='F07_false_mode_pickup' else 0]));target=settle['samples'][-1]['stamp_sim']+.1;scans=json.load(open(folder/'laser_scans.json'));record=min(scans,key=lambda r:abs(stamp(r['msg']['header']['stamp'])-target));m=record['msg'];t=stamp(m['header']['stamp']);snaps=[r for r in json.load(open(folder/'tf_snapshots.json')) if 'map<-base_footprint' in r['transforms'] and 'base_footprint<-front_laser_link' in r['transforms']];snap=min(snaps,key=lambda r:abs(r['sim']-t))
 def planar(tf):
  v=tf['transform'];q=v['rotation'];return np.array([v['translation'].get('x',0),v['translation'].get('y',0),Rotation.from_quat([q.get(k,1. if k=='w' else 0.) for k in ['x','y','z','w']]).as_euler('xyz')[2]])
 prior=planar(snap['transforms']['map<-base_footprint']);laser=planar(snap['transforms']['base_footprint<-front_laser_link']);r=np.array(m['ranges']);angles=m['angle_min']+np.arange(len(r))*m['angle_increment'];idx=np.flatnonzero(np.isfinite(r)&(r>.26)&(r<6.))[::3];local=transform(np.c_[r[idx]*np.cos(angles[idx]),r[idx]*np.sin(angles[idx])],laser);np.savez_compressed(out/(name+'_inputs.npz'),local=local,starts=starts,delta=delta,lens=lens,prior=prior,known=known,laser=laser,scan_ranges=r,angle_min=m['angle_min'],angle_increment=m['angle_increment'],scan_stamp=t);result={'case':name,'raw_session':str(folder),'scan_stamp':t,'tf_sample_difference_sim_s':abs(snap['sim']-t),'prior':prior.tolist(),'checkpoint':known,'truth_used_for_estimation':False}
 try:
  q,report=propose_checkpoint(local,starts,delta,lens,prior,np.array(known),lambda q:Docking.footprint_safe(dummy,q),laser[:2]);result.update(accepted=True,proposal=q.tolist(),report=report)
  # Only here does simulator truth enter independent evaluation.
  gt=min(json.load(open(folder/'poses_ground_truth.json')),key=lambda x:abs(x['wall']-record['wall']));o=next(x for x in gt['data'] if x['name']=='mobile_manipulator');truth=np.array([o['position'].get(k,0) for k in 'xy']);qq=o['orientation'];yaw=Rotation.from_quat([qq.get(k,1. if k=='w' else 0.) for k in ['x','y','z','w']]).as_euler('xyz')[2];result.update(position_error_m=float(np.linalg.norm(q[:2]-truth)),yaw_error_rad=abs(math.remainder(q[2]-yaw,2*math.pi)))
 except ValueError as error:result.update(accepted=False,reason=str(error))
 # Replay the actual cold-registration method as well, without a ROS node.
 from sensor_msgs.msg import LaserScan
 from geometry_msgs.msg import TransformStamped
 from rosidl_runtime_py.set_message import set_message_fields
 scanmsg=LaserScan();set_message_fields(scanmsg,m);trans={}
 for key in ['map<-base_footprint','base_footprint<-front_laser_link']:
  tfmsg=TransformStamped();set_message_fields(tfmsg,snap['transforms'][key]);trans[key]=tfmsg
 node=types.SimpleNamespace(lookup_transform=lambda a,b,c:trans[a+'<-'+b],analytic_scan_jacobian=True,validate_visible_initial_modes=True,starts=starts,delta=delta,lens=lens,boxes=boxes,get_parameter=lambda name:types.SimpleNamespace(value=True),evidence=lambda prefix,data:None);node.footprint_safe=lambda q:Docking.footprint_safe(node,q)
 try:
  cold,fit=Docking.fit_scan(node,scanmsg,validation_time=t);result['visible_cold_fit']={'passed':True,'pose':cold.tolist(),'fit':fit}
 except ValueError as error:result['visible_cold_fit']={'passed':False,'reason':str(error)}
 (out/(name+'.json')).write_text(json.dumps(result,indent=2)+'\n');return result
with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:rows=list(pool.map(run,cases))
# A featureless corridor leaves longitudinal position unobservable: reject.
x=np.linspace(-1,1,100);local=np.r_[np.c_[x,np.ones(100)],np.c_[x,-np.ones(100)]];ss=np.array([[[-10.,1.],[10.,1.]],[[-10.,-1.],[10.,-1.]]]);dd=ss[:,1]-ss[:,0]
try:propose_checkpoint(local,ss[:,0],dd,(dd*dd).sum(1),np.zeros(3),np.zeros(3),lambda q:True,np.zeros(2));ambiguous=False
except ValueError as e:ambiguous='ambiguous' in str(e)
result={'cases':rows,'ambiguous_featureless_corridor_rejected':ambiguous,'workers':4,'physical_execution':False,'fresh_multiscan_runtime_validation_still_required':True};(out/'summary.json').write_text(json.dumps(result,indent=2)+'\n');print([(r['case'],r['accepted'],r.get('position_error_m'),r.get('reason')) for r in rows]);print('Ambiguous corridor rejected:',ambiguous)
