#!/usr/bin/env python3
"""Audit recorded PVA commands and actual controller reference/feedback; no motion."""
import argparse,json,csv,math,xml.etree.ElementTree as E,os
from pathlib import Path
import numpy as np,yaml
R=Path(__file__).resolve().parents[1]

def seconds(t):return t['sec']+t['nanosec']*1e-9

def coefficients(p0,v0,a0,p1,v1,a1,T):
 c=np.array([p0,v0*T,a0*T*T/2,0.,0.,0.]);c[3:]=np.linalg.solve(np.array([[1,1,1],[3,4,5],[6,12,20]],float),[p1-sum(c[:3]),v1*T-c[1]-2*c[2],a1*T*T-2*c[2]]);return c

def values(c,s,T,order=0):return np.polynomial.polynomial.polyval(s,np.polynomial.polynomial.polyder(c,order))/T**order

def extrema(c,T,order):
 d=np.polynomial.polynomial.polyder(c,order+1);roots=np.polynomial.polynomial.polyroots(d) if np.any(abs(d)>1e-12) else [];x=[0.,1.]+[float(v.real) for v in roots if abs(v.imag)<1e-8 and 0<v.real<1];v=[float(values(c,s,T,order)) for s in x];return min(v),max(v)

def make_trajectory(jt):
 points=jt['points'];names=jt['joint_names'];ts=np.array([seconds(p['time_from_start']) for p in points]);assert len(points)>1 and np.all(np.diff(ts)>0)
 assert all(len(p[k])==len(names) and np.isfinite(p[k]).all() for p in points for k in ['positions','velocities','accelerations'])
 coeff=[]
 for a,b,T in zip(points[:-1],points[1:],np.diff(ts)):coeff.append(np.array([coefficients(*v,T) for v in zip(a['positions'],a['velocities'],a['accelerations'],b['positions'],b['velocities'],b['accelerations'])]))
 return ts,np.array(coeff)

def sample(ts,c,t,order=0):
 i=min(max(int(np.searchsorted(ts,t,side='right'))-1,0),len(c)-1);T=ts[i+1]-ts[i];s=(t-ts[i])/T;return np.array([values(v,s,T,order) for v in c[i]])

def main():
 p=argparse.ArgumentParser();p.add_argument('--session',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();out=a.output.resolve();assert out.is_relative_to(R) and not out.exists();out.mkdir(parents=True);exe=json.load(open(a.session/'execution_trajectories.json'));ctrl=json.load(open(a.session/'controller_states.json'));model=E.parse(a.session/'robot.urdf').getroot();poslimits={j.get('name'):(float(j.find('limit').get('lower')),float(j.find('limit').get('upper'))) for j in model.findall('joint') if j.find('limit') is not None and j.find('limit').get('lower') is not None};limits=yaml.safe_load((R/'src/mobile_manipulator_moveit_config/config/joint_limits.yaml').read_text())['joint_limits'];results=[];trajs=[];interior_violations=[]
 for index,msg in enumerate(exe):
  jt=msg['joint_trajectory'];ts,c=make_trajectory(jt);trajs.append((ts,c));mn=np.full((3,len(jt['joint_names'])),np.inf);mx=-mn.copy();jerk=[]
  for i,C in enumerate(c):
   T=ts[i+1]-ts[i]
   for j,coef in enumerate(C):
    for order in range(3):lo,hi=extrema(coef,T,order);mn[order,j]=min(mn[order,j],lo);mx[order,j]=max(mx[order,j],hi)
    jerk.append(max(abs(v) for v in extrema(coef,T,3)))
  for j,name in enumerate(jt['joint_names']):
   low,high=poslimits[name];violations=[]
   if mn[0,j]<low-1e-8 or mx[0,j]>high+1e-8:violations.append('position')
   if max(abs(mn[1,j]),abs(mx[1,j]))>limits[name]['max_velocity']+1e-7:violations.append('velocity')
   if max(abs(mn[2,j]),abs(mx[2,j]))>limits[name]['max_acceleration']+1e-7:violations.append('acceleration')
   if violations:interior_violations.append({'trajectory':index,'joint':name,'violations':violations,'position_range':[mn[0,j],mx[0,j]],'max_velocity':max(abs(mn[1,j]),abs(mx[1,j])),'max_acceleration':max(abs(mn[2,j]),abs(mx[2,j]))})
  results.append({'index':index,'joint_names':jt['joint_names'],'points':len(ts),'header':jt['header'],'first_time':float(ts[0]),'duration_s':float(ts[-1]),'all_points_have_pva':True,'max_abs_acceleration':float(max(abs(mn[2]).max(),abs(mx[2]).max())),'jerk_abs_max':max(jerk),'jerk_continuity_claimed':False})
 matches=[];tracking=[]
 for row in ctrl:
  m=row['msg'];ref=m['reference'];fb=m['feedback'];t=seconds(ref['time_from_start'])
  if t<=.002 or len(ref['positions'])!=6:continue
  candidates=[]
  for i,(ts,c) in enumerate(trajs):
   if ts[0]<=t<=ts[-1]:
    pred=sample(ts,c,t);err=float(np.max(abs(pred-np.array(ref['positions']))));candidates.append((err,i))
  if not candidates:continue
  err,i=min(candidates);ts,c=trajs[i]
  if err<1e-4:
   accelerr=float(np.max(abs(sample(ts,c,t,2)-np.array(ref['accelerations'])))) if len(ref['accelerations'])==6 else None
   matches.append({'source_sim':seconds(m['header']['stamp']),'trajectory':i,'time_from_start':t,'native_quintic_position_match_max_rad':err,'native_quintic_acceleration_match_max_rad_s2':accelerr});tracking.append({'source_sim':seconds(m['header']['stamp']),'reference_q':ref['positions'],'measured_q':fb['positions'],'reference_v':ref['velocities'],'measured_v':fb['velocities'],'reference_a':ref['accelerations'],'measured_a':fb['accelerations'],'position_error_max_rad':float(np.max(abs(np.array(ref['positions'])-fb['positions'])))})
 nativefile=R/'docs/verification/kitchen_objects_quintic_20261027/native_samples.csv';native=[]
 if nativefile.exists():
  C=coefficients(.2,.15,-.1,.8,-.05,.2,2.)
  for row in csv.DictReader(open(nativefile)):
   t=float(row['seconds']);native.extend([abs(values(C,t/2,2,o)-float(row[k])) for o,k in enumerate(['position','velocity','acceleration'])])
 summary={'source_session':str(a.session),'execution_trajectories':results,'exact_polynomial_interior_limit_violations':interior_violations,'controller_reference_matches':len(matches),'matches_per_trajectory':{str(i):sum(v['trajectory']==i for v in matches) for i in range(len(trajs))},'native_library_vs_reconstruction_max_error':max(native) if native else None,'matched_tracking_max_position_error_rad':max([r['position_error_max_rad'] for r in tracking],default=None),'collision_status':'Native quintic reconstruction audited for numeric bounds only; full interpolated robot/payload FCL still required. Existing planner/preflight collision evidence is separate.','actual_use_scope':'Recorded executed commands and real controller reference/feedback; native installed JTC library numerical crosscheck is separate from physical evidence.'}
 (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n');(out/'controller_matches.json').write_text(json.dumps(matches,indent=2)+'\n');(out/'tracking.json').write_text(json.dumps(tracking,indent=2)+'\n');print(json.dumps({k:v for k,v in summary.items() if k!='execution_trajectories'},indent=2))
 os.environ['MPLCONFIGDIR']=str(R/'log/kitchen_objects_quintic_20261027/matplotlib');import matplotlib;matplotlib.use('Agg');import matplotlib.pyplot as plt
 if tracking:
  fig,axs=plt.subplots(3,1,figsize=(11,8),sharex=True);t=np.array([r['source_sim'] for r in tracking]);t-=t[0]
  for axis,key,label in zip(axs,['q','v','a'],['Joint position(rad)','Joint velocity(rad/s)','Joint acceleration(rad/s²)']):
   axis.plot(t,[r['reference_'+key][1] for r in tracking],label='Controller reference shoulder lift')
   if any(len(r['measured_'+key])==6 for r in tracking):axis.plot(t,[r['measured_'+key][1] if len(r['measured_'+key])==6 else np.nan for r in tracking],alpha=.7,label='Physical feedback')
   else:axis.text(.02,.8,'Physical acceleration not published; reference only',transform=axis.transAxes)
   axis.set_ylabel(label);axis.grid(alpha=.2);axis.legend(fontsize=8)
  axs[-1].set_xlabel('Source simulation seconds (gaps include other mission phases)');fig.tight_layout();fig.savefig(out/'tracking.png',dpi=150);plt.close(fig)
if __name__=='__main__':main()
