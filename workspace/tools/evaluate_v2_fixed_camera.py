#!/usr/bin/env python3
"""Saved fixed-camera RGB evaluation. Fit process never receives simulator truth."""
import os
os.environ.setdefault('OPENBLAS_NUM_THREADS','1');os.environ.setdefault('OMP_NUM_THREADS','1')
import argparse,json,bisect,time,hashlib,sys,concurrent.futures
from pathlib import Path
import cv2,numpy as np
from scipy.spatial.transform import Rotation,Slerp
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/perception_stage2'))
from perception_stage2.fixed_camera_cylinder import fit_cylinder
from stage3_evidence_time import source_sim
R=Path(__file__).resolve().parents[1]
def fit(task):
 cv2.setNumThreads(1);image=Path(task['image']);im=cv2.imread(str(image));h,w=im.shape[:2];f=w/2/np.tan(.7);K=np.array([[f,0,w/2],[0,f,h/2],[0,0,1.]])
 T=np.eye(4);T[:3,3]=[3.8,-4,1.5];T[:3,:3]=Rotation.from_euler('xyz',[0,.785,0]).as_matrix()@np.array([[0,0,1],[-1,0,0],[0,-1,0]])
 return {**task,'fit':fit_cylinder(im,K,T),'image_sha256':hashlib.sha256(image.read_bytes()).hexdigest()}
def main():
 p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--workers',type=int,default=2);a=p.parse_args();assert 1<=a.workers<=4 and not a.output.exists();a.output.mkdir(parents=True)
 old=json.load(open(R/'docs/verification/stage4/overnight_reliability_speed/trials.json'));cases=[('M01',Path(next(x['session'] for x in old if x['id']=='M01_original_h12_B')))]
 frozen=json.load(open(R/'docs/verification/stage4/expanded_20261026/trial_ledger_v2.json'))
 metrics=json.load(open(R/'docs/verification/stage4/expanded_20261026/expanded_metrics.json'))
 for category,stage in [('success','success'),('tipping_failure','placement_or_tipping'),('nonfinger_contact_failure','nonfinger_payload_contact')]:
  ids=[x['trial_id'] for x in metrics if x['failure_stage']==stage]
  candidates=[x for x in frozen if x['trial_id'] in ids]
  if candidates:cases.append((category,Path(candidates[0]['session'])))
 tasks=[];truth={};clock={}
 for label,s in cases:
  fs=json.load(open(s/'feedback.json'));ft=[v['wall'] for v in fs];groups={}
  for im in sorted((s/'delivery_images').glob('*.png')):
   i=bisect.bisect_right(ft,float(im.stem))-1;phase=fs[i]['msg']['current_step'] if i>=0 else 'START'
   if phase not in ['PRECISION_DOCK','PREPARE_PLACE','LOCALIZE_DOCK','VALIDATE_HELD_MODEL','EXECUTE_PLACE','REFRESH_SUPPORTED_PAYLOAD','HOLD_SUPPORTED_ARM','CLEAR_RELEASE','RETREAT_PLACE','STOW_ARM_PLACE']:continue
   groups.setdefault(phase,[]).append(im)
  for phase,ims in groups.items():
   for i in sorted(set(np.linspace(0,len(ims)-1,min(4,len(ims)),dtype=int))):tasks.append({'case':label,'session':str(s),'phase':phase,'image':str(ims[i]),'image_receive_wall':float(ims[i].stem)})
  clock[label]=np.asarray(json.load(open(s/'clock.json')));rows={}
  for packet in json.load(open(s/'poses_ground_truth.json')):
   t=source_sim(packet);obj=next((x for x in packet['data'] if x['name']=='workpiece'),None)
   if t is not None and obj:rows[t]=obj
  ts=np.array(sorted(rows));xyz=np.array([[rows[t]['position'][k] for k in 'xyz'] for t in ts]);quat=Rotation.from_quat([[rows[t]['orientation'].get(k,1 if k=='w' else 0) for k in ['x','y','z','w']] for t in ts]);truth[label]=(ts,xyz,Slerp(ts,quat))
 begin=time.perf_counter();out=[]
 with concurrent.futures.ProcessPoolExecutor(max_workers=a.workers) as pool:
  for row in pool.map(fit,tasks):
   x=row['fit'];c=clock[row['case']];t=float(np.interp(row['image_receive_wall'],c[:,0],c[:,1]));row['approximate_sim_from_receive_time']=t
   if x['valid']:
    ts,xyz,rot=truth[row['case']]
    if ts[0]<=t<=ts[-1]:
     pos=np.array([np.interp(t,ts,xyz[:,k]) for k in range(3)]);axis=rot(t).apply([0,0,1.]);row['independent_error_mm']=float(np.linalg.norm(pos-x['position_world'])*1000);row['independent_axis_error_deg']=float(np.degrees(np.arccos(np.clip(abs(axis@np.array(x['axis_world'])),-1,1))))
   out.append(row);(a.output/'partial.json').write_text(json.dumps(out,indent=2)+'\n')
 summaries={}
 for label,_ in cases:
  rows=[r for r in out if r['case']==label];v=[r for r in rows if 'independent_error_mm' in r];summaries[label]={'n':len(rows),'fitted':len(v),'mean_position_error_mm':float(np.mean([r['independent_error_mm'] for r in v])) if v else None,'max_position_error_mm':max([r['independent_error_mm'] for r in v],default=None),'mean_axis_error_deg':float(np.mean([r['independent_axis_error_deg'] for r in v])) if v else None,'mean_fit_ms':float(np.mean([r['fit']['elapsed_ms'] for r in v])) if v else None}
 j={'workers':a.workers,'wall_seconds':time.perf_counter()-begin,'fit_inputs':'RGB + static SDF camera calibration + physical cylinder dimensions only','truth_usage':'after fit, independent evaluation only; frame receive timing is approximate and cannot certify moving-pose accuracy','execution_valid':False,'summary':summaries,'frames':out};(a.output/'result.json').write_text(json.dumps(j,indent=2)+'\n');print(summaries)
if __name__=='__main__':main()
