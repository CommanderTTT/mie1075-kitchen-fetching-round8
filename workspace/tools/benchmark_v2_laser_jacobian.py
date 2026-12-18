#!/usr/bin/env python3
"""Offline equivalence/speed experiment on saved laser data. No runtime commands."""
import os
os.environ.setdefault('OPENBLAS_NUM_THREADS','1');os.environ.setdefault('OMP_NUM_THREADS','1')
import argparse,json,time,sys
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
R=Path(__file__).resolve().parents[1]
class ExactSegmentResidual:
 def __init__(self,local,starts,delta,lens):self.local=local;self.starts=starts;self.delta=delta;self.lens=lens;self.q=None;self.evals=0
 def update(self,q):
  if self.q is not None and np.array_equal(q,self.q):return
  self.q=np.array(q).copy();self.evals+=1;c,s=np.cos(q[2]),np.sin(q[2]);x,y=self.local.T;p=np.c_[c*x-s*y+q[0],s*x+c*y+q[1]];d=p[:,None,:]-self.starts[None,:,:];alpha=np.clip(np.sum(d*self.delta[None,:,:],axis=2)/self.lens,0,1);v=d-alpha[:,:,None]*self.delta[None,:,:];sq=(v*v).sum(2);i=np.argmin(sq,axis=1);chosen=v[np.arange(len(p)),i];self.r=np.sqrt(sq[np.arange(len(p)),i]);unit=chosen/np.maximum(self.r[:,None],1e-12);dyaw=np.c_[-s*x-c*y,c*x-s*y];self.j=np.c_[unit,np.sum(unit*dyaw,axis=1)]
 def residual(self,q):self.update(q);return self.r.copy()
 def jacobian(self,q):self.update(q);return self.j.copy()
def transform(p,q):
 c,s=np.cos(q[2]),np.sin(q[2]);return p@np.array([[c,s],[-s,c]])+q[:2]
def main():
 p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--failure-session',type=Path);a=p.parse_args();assert not a.output.exists();a.output.mkdir(parents=True)
 boxes=json.load(open(R/'src/mobile_manipulator_gazebo/config/kitchen_scene.json'))['boxes'];segments=[]
 for b in boxes:
  x,y,z=b['center'];sx,sy,sz=b['size']
  if not z-sz/2<=.352<=z+sz/2:continue
  x0,y0,x1,y1=x-sx/2,y-sy/2,x+sx/2,y+sy/2;segments.extend([[[x0,y0],[x1,y0]],[[x1,y0],[x1,y1]],[[x1,y1],[x0,y1]],[[x0,y1],[x0,y0]]])
 ss=np.array(segments);starts=ss[:,0];delta=ss[:,1]-starts;lens=(delta*delta).sum(1);old=json.load(open(R/'docs/verification/stage4/overnight_reliability_speed/trials.json'));cases=[]
 for id in ([] if a.failure_session else ['B00_original_active','T09_original_h12_transport','T14_v2_openview_transport']):
  s=Path(next(x['session'] for x in old if x['id']==id));scans=json.load(open(s/'laser_scans.json'));snap=json.load(open(s/'tf_snapshots.json'));dock=json.load(open(next(s.glob('precision_pickup_*.json'))));end=dock['samples'][-1]['sim'];stamp=lambda h:h['sec']+h['nanosec']*1e-9
  for offset in [0.,-4.]:
   scan=min(scans,key=lambda x:abs(stamp(x['msg']['header']['stamp'])-(end+offset)))['msg'];t=stamp(scan['header']['stamp']);tf=min([x for x in snap if 'base_footprint<-front_laser_link' in x['transforms']],key=lambda x:abs(x['sim']-t))['transforms']['base_footprint<-front_laser_link']['transform'];rot=tf['rotation'];yaw=Rotation.from_quat([rot[k] for k in ['x','y','z','w']]).as_euler('xyz')[2];laser=np.array([tf['translation']['x'],tf['translation']['y'],yaw]);ranges=np.array(scan['ranges']);angles=scan['angle_min']+np.arange(len(ranges))*scan['angle_increment'];idx=np.flatnonzero(np.isfinite(ranges)&(ranges>.26)&(ranges<6.))[::3];local=transform(np.c_[ranges[idx]*np.cos(angles[idx]),ranges[idx]*np.sin(angles[idx])],laser);initial=np.array(dock['last_estimate']);cases.append((id+str(offset),local,initial))
 if a.failure_session:
  s=a.failure_session;dock=json.load(open(next(s.glob('precision_pickup_*.json'))));requested=next(x['stamp_sim'] for x in dock['state_trace'] if x['kind']=='tf_wait' and x['target']=='map');stamp=lambda h:h['sec']+h['nanosec']*1e-9;scans=json.load(open(s/'laser_scans.json'));snap=json.load(open(s/'tf_snapshots.json'));selected=min(scans,key=lambda x:abs(stamp(x['msg']['header']['stamp'])-requested))['msg'];ranges=np.array(selected['ranges']);angles=selected['angle_min']+np.arange(len(ranges))*selected['angle_increment'];idx=np.flatnonzero(np.isfinite(ranges)&(ranges>.26)&(ranges<6.))[::3]
  for offset in [-.2,0,.2]:
   chosen=min(snap,key=lambda x:abs(x['sim']-(requested+offset)));t=chosen['transforms']['map<-base_footprint']['transform'];r=t['rotation'];initial=np.array([t['translation']['x'],t['translation']['y'],Rotation.from_quat([r[k] for k in ['x','y','z','w']]).as_euler('xyz')[2]]);laser=np.array([.429646,0.,0.]);local=transform(np.c_[ranges[idx]*np.cos(angles[idx]),ranges[idx]*np.sin(angles[idx])],laser);cases.append(('failed-near-prior'+str(offset),local,initial))
  (a.output/'input_timing.json').write_text(json.dumps({'requested_scan_stamp':requested,'nearest_saved_scan_stamp':stamp(selected['header']['stamp']),'exact_runtime_scan_saved':stamp(selected['header']['stamp'])==requested,'prior_snapshots_are_approximate':True},indent=2)+'\n')
 def footprint_safe(q):
  c,s=np.cos(q[2]),np.sin(q[2]);axes=[np.array([1.,0]),np.array([0.,1]),np.array([c,s]),np.array([-s,c])];corners=transform(np.array([[.505,.36],[.505,-.36],[-.505,-.36],[-.505,.36]]),q)
  for b in boxes:
   if b['model']=='ground_plane' or b['id']=='kitchen_floor':continue
   x,y,_=b['center'];sx,sy,_=b['size'];other=np.array([[x-sx/2,y-sy/2],[x-sx/2,y+sy/2],[x+sx/2,y-sy/2],[x+sx/2,y+sy/2]])
   if all(not(np.max(corners@axis)<np.min(other@axis) or np.max(other@axis)<np.min(corners@axis)) for axis in axes):return False
  return True
 results=[]
 for id,local,initial in cases:
  # Verify piecewise analytic derivatives independently, before solver comparison.
  f=ExactSegmentResidual(local,starts,delta,lens);q=initial+np.array([.011,-.007,.003]);eps=1e-6;numeric=np.column_stack([(f.residual(q+np.eye(3)[k]*eps)-f.residual(q-np.eye(3)[k]*eps))/(2*eps) for k in range(3)]);error=float(np.max(abs(f.jacobian(q)-numeric)));pair={}
  for method in ['finite_difference','analytic']:
   begin=time.perf_counter();best=None;count=0;candidates=[]
   for dx in [-.25,0,.25]:
    for dy in [-.4,-.2,0,.2,.4]:
     f=ExactSegmentResidual(local,starts,delta,lens);b=np.array([.3,.6,.3]);fit=least_squares(f.residual,initial+[dx,dy,0],jac=f.jacobian if method=='analytic' else '2-point',bounds=(initial-b,initial+b),loss='soft_l1',f_scale=.025,max_nfev=80);r=f.residual(fit.x);score=float(np.mean(np.minimum(r,.2)**2));count+=f.evals
     candidates.append({'pose':fit.x.tolist(),'score':score,'footprint_safe':footprint_safe(fit.x),'fit_quality_pass':bool(np.median(r)<=.018 and np.mean(r<.03)>=.85 and np.all(np.abs(fit.x-initial)<=b*.98))})
     if best is None or score<best['score']:best={'score':score,'pose':fit.x.tolist(),'median_residual':float(np.median(r)),'inliers':float(np.mean(r<.03))}
   pair[method]={'wall_seconds':time.perf_counter()-begin,'residual_evals':count,'best':best,'initial':initial.tolist(),'candidates':candidates,'best_physically_valid':min([v for v in candidates if v['footprint_safe'] and v['fit_quality_pass']],key=lambda v:v['score'],default=None)}
  aa=np.array(pair['analytic']['best']['pose']);bb=np.array(pair['finite_difference']['best']['pose']);results.append({'id':id,'jacobian_max_abs_error':error,'pose_max_abs_difference':float(np.max(abs(aa-bb))),'methods':pair});(a.output/'partial.json').write_text(json.dumps(results,indent=2)+'\n')
 (a.output/'result.json').write_text(json.dumps({'cases':results,'runtime_changes':False,'same_seeds_bounds_loss_max_nfev':True},indent=2)+'\n');print([(x['id'],x['jacobian_max_abs_error'],x['pose_max_abs_difference'],x['methods']['finite_difference']['wall_seconds']/x['methods']['analytic']['wall_seconds']) for x in results])
if __name__=='__main__':main()
