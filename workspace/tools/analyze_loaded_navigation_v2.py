#!/usr/bin/env python3
"""Independent source-time alignment of odometry/contact/relative-pose evidence."""
import json,sys
from pathlib import Path
import numpy as np
R=Path(__file__).resolve().parents[1];D=R/'docs/verification/kitchen_objects_transport_delivery_v2';name=sys.argv[1];trial=next(x for x in json.load(open(D/'trials.json')) if x['id']==name);s=Path(trial['session']);clock=np.array(json.load(open(s/'clock.json')));events=json.load(open(s/'feedback.json'));audit=json.load(open(D/name/'held_model_audit.json'))['samples'];odom=json.load(open(s/'odom.json'))
def stamp(m):return float(m.get('sec',0))+float(m.get('nanosec',m.get('nsec',0)))*1e-9
rows=[]
for x in odom:
 m=x['msg'];t=stamp(m['header']['stamp']);v=m['twist']['twist'];rows.append([t,v['linear']['x'],v['angular']['z']])
a=np.array(rows);keep=np.r_[True,np.diff(a[:,0])>1e-6] if len(a) else [];a=a[keep];dt=np.diff(a[:,0]);acc=np.diff(a[:,1:],axis=0)/dt[:,None] if len(a)>1 else np.zeros((1,2));bad=next((x for x in audit if x['directed_axis_error_deg']>5),None);forbidden=[]
for packet in json.load(open(s/'contacts.json')):
 for c in packet['data'].get('contact',[]):
  pair=c.get('collision1',{}).get('name','')+' '+c.get('collision2',{}).get('name','')
  if 'mobile_manipulator::' in pair and 'finger_' not in pair:forbidden.append({'sim':float(np.interp(packet['wall'],clock[:,0],clock[:,1])),'pair':pair,'positions':c.get('position',[])})
result={'trial':name,'odom_samples':len(a),'max_abs_forward_velocity_m_s':float(abs(a[:,1]).max()) if len(a) else None,'max_abs_yaw_velocity_rad_s':float(abs(a[:,2]).max()) if len(a) else None,'p95_abs_forward_acceleration_m_s2':float(np.percentile(abs(acc[:,0]),95)),'max_abs_forward_acceleration_m_s2':float(abs(acc[:,0]).max()),'p95_abs_yaw_acceleration_rad_s2':float(np.percentile(abs(acc[:,1]),95)),'max_abs_yaw_acceleration_rad_s2':float(abs(acc[:,1]).max()),'first_relative_axis_over5deg':bad,'first_forbidden_contact':forbidden[0] if forbidden else None,'interpretation':'source-aligned physical diagnostic, not proof of causality; finite-difference odometry acceleration can contain measurement jitter; no runtime GT input'};(D/name/'navigation_dynamics.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
