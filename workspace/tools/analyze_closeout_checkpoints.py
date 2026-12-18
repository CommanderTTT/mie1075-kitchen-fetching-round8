#!/usr/bin/env python3
"""Parallel saved-scan regression: old/new initial-route measurement maps.
Ground truth is read only AFTER each observation-based fit for independent error.
"""
import argparse,concurrent.futures,json,math,os,subprocess
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from perception_stage2.checkpoint_geometry import propose_checkpoint
from perception_stage2.laser_reference import static_visual_segments
from perception_stage2.docking import Docking
R=Path(__file__).resolve().parents[1];D=Path(os.environ['THREE_OBJECT_EVIDENCE_ROOT'])
def run(case):
 identifier,index=case;trial=next(t for t in json.load(open(D/'trials.json')) if t['id']==identifier);s=Path(trial['session']);fixture=Path(trial['fixture']);clock=np.array(json.load(open(s/'clock.json')));events=[json.loads(x) for x in (s/'navigation_events.jsonl').read_text().splitlines()];results=[r for r in events if r['event']=='result'];event=results[index];begin=float(np.interp(event['clock_sim'],clock[:,1],clock[:,0]));later=[float(np.interp(e['clock_sim'],clock[:,1],clock[:,0])) for e in events if e['event']=='goal_sent' and e['clock_sim']>event['clock_sim']];end=min(later,default=begin+15)
 settles=[json.load(open(f)) for f in s.glob('precision_start_settle*')];settles=[x for x in settles if x['samples'] and begin<=x['samples'][-1]['wall']<=end];assert settles
 stop=max(x['samples'][-1]['wall'] for x in settles);scan=min(json.load(open(s/'laser_scans.json')),key=lambda r:abs(r['wall']-(stop-.06)));m=scan['msg'];tf=min(json.load(open(s/'tf_snapshots.json')),key=lambda r:abs(r['wall']-scan['wall']))['transforms'];t=tf['map<-base_footprint']['transform'];q=t['rotation'];prior=np.array([t['translation'].get(k,0) for k in ['x','y']]+[Rotation.from_quat([q.get(k,0 if k!='w' else 1) for k in ['x','y','z','w']]).as_euler('xyz')[2]]);t=tf['base_footprint<-front_laser_link']['transform'];q=t['rotation'];yaw=Rotation.from_quat([q.get(k,0 if k!='w' else 1) for k in ['x','y','z','w']]).as_euler('xyz')[2];origin=np.array([t['translation'].get(k,0) for k in ['x','y']]);ranges=np.array(m['ranges']);angles=m['angle_min']+np.arange(len(ranges))*m['angle_increment'];idx=np.flatnonzero(np.isfinite(ranges)&(ranges>.26)&(ranges<6))[::3];xy=np.c_[ranges[idx]*np.cos(angles[idx]),ranges[idx]*np.sin(angles[idx])];c,ss=np.cos(yaw),np.sin(yaw);local=xy@np.array([[c,ss],[-ss,c]])+origin
 node=Docking.__new__(Docking);node.boxes=json.load(open(R/'src/mobile_manipulator_gazebo/config/kitchen_scene.json'))['boxes'];node.get_parameter=lambda name:type('Param',(),{'value':True})();segments=[]
 for b in node.boxes:
  x,y,z=b['center'];sx,sy,sz=b['size']
  if not z-sz/2<=.352<=z+sz/2:continue
  corners=np.array([[x-sx/2,y-sy/2],[x+sx/2,y-sy/2],[x+sx/2,y+sy/2],[x-sx/2,y+sy/2]])
  segments.extend([[corners[i],corners[(i+1)%4]] for i in range(4)])
 old=np.array(segments);extra,provenance=static_visual_segments(fixture/'world.sdf');checkpoint=np.array([[0,2.5,0],[2.5,2.5,0]][index]);outputs={}
 for method,segs,seeds in [('old_collision_reference',old,(0.,)),('visual_reference_only',np.concatenate([old,extra]),(0.,)),('visual_reference_yaw_multistart',np.concatenate([old,extra]),(0.,-.15,.15))]:
  starts=segs[:,0];delta=segs[:,1]-starts;lens=(delta**2).sum(1)
  try:q,report=propose_checkpoint(local,starts,delta,lens,prior,checkpoint,node.footprint_safe,origin,yaw_seed_offsets=seeds);outputs[method]={'accepted':True,'pose':q.tolist(),'report':report}
  except ValueError as e:outputs[method]={'accepted':False,'reason':str(e),'candidates':getattr(e,'candidates',[])}
 # Independent truth comparison never enters fitting/selection.
 truth=min(json.load(open(s/'poses_ground_truth.json')),key=lambda r:abs(r['wall']-scan['wall']));obj=next(v for v in truth['data'] if v['name']=='mobile_manipulator');q=obj['orientation'];true=np.array([obj['position'].get(k,0) for k in ['x','y']]+[Rotation.from_quat([q.get(k,0 if k!='w' else 1) for k in ['x','y','z','w']]).as_euler('xyz')[2]])
 for result in outputs.values():
  if result['accepted']:result['independent_error_mm']=float(np.linalg.norm(np.array(result['pose'])[:2]-true[:2])*1000);result['independent_yaw_error_deg']=float(abs(math.remainder(result['pose'][2]-true[2],2*math.pi))*180/math.pi)
 return {'trial':identifier,'checkpoint_index':index,'raw_session':str(s),'scan_stamp':m['header']['stamp'],'scan_wall':scan['wall'],'prior_from_recorded_TF':prior.tolist(),'dynamic_target_truth_used_for_fitting':False,'extra_static_segments':len(extra),'results':outputs}
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--case',action='append',required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();cases=[(v.rsplit(':',1)[0],int(v.rsplit(':',1)[1])) for v in a.case]
 with concurrent.futures.ProcessPoolExecutor(max_workers=4) as pool:rows=list(pool.map(run,cases))
 result={'workers':4,'cases':rows,'scope':'Diagnostic saved stationary scans, not untouched test set or online navigation proof. Same quality/visibility/trust/footprint thresholds. Static-world visual reference excludes all dynamic targets.'};a.output.write_text(json.dumps(result,indent=2)+'\n');print([(r['trial'],r['checkpoint_index'],{k:v['accepted'] for k,v in r['results'].items()}) for r in rows])
