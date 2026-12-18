#!/usr/bin/env python3
"""Physical post-retreat placement evidence, offline only; never controls robot."""
import argparse,json,math
from pathlib import Path
import numpy as np
from analyze_grasp_stage3 import entity_name
from stage3_evidence_time import align_packets
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('session',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args();assert a.output.resolve().is_relative_to(ROOT)
def read(name):
 rows=json.loads((a.session/(name+'.json')).read_text())
 if name in ['contacts','poses_ground_truth']:
  return align_packets(rows,np.array(json.loads((a.session/'clock.json').read_text())))
 return rows
outcome=read('outcome');finish=outcome.get('finished_sim');clock=np.array(read('clock'));samples=[]
for row in read('poses_ground_truth'):
 sim=float(np.interp(row['wall'],clock[:,0],clock[:,1]))
 if finish is None or sim<finish+1:continue
 for obj in row['data']:
  if obj['name']!='workpiece':continue
  pos=obj['position'];q=obj['orientation'];zz=1-2*(q.get('x',0)**2+q.get('y',0)**2);bottom=pos['z']-.20*abs(zz)-.03*math.sqrt(max(0,1-zz*zz));samples.append({'sim':sim,'x':pos['x'],'y':pos['y'],'z':pos['z'],'axis_abs_z':abs(zz),'bottom':bottom})
success=bool((outcome.get('result') or {}).get('result',{}).get('success'));retreat_completed=success and any(x['msg'].get('current_step')=='STOW_ARM_PLACE' for x in read('feedback'));floor_times=[];finger_times=[]
for row in read('contacts'):
 sim=float(np.interp(row['wall'],clock[:,0],clock[:,1]))
 if finish is None or sim<finish:continue
 for c in row['data'].get('contact',[]):
  names=entity_name(c.get('collision1'))+' '+entity_name(c.get('collision2'))
  if 'workpiece' not in names:continue
  if 'place_table::' in names and 'base_col' in names:floor_times.append(sim)
  if 'finger_left' in names or 'finger_right' in names:finger_times.append(sim)
metrics={'session':str(a.session),'action_success':success,'placement_retreat_completed':retreat_completed,'action_result_sim':finish,'truth_usage':'offline physical evaluation only','post_action_samples':len(samples),'container_floor_contact_packets':len(floor_times),'finger_contact_packets_after_action':len(finger_times)}
if samples:
 data=np.array([[s['x'],s['y'],s['z'],s['axis_abs_z'],s['bottom']] for s in samples]);duration=samples[-1]['sim']-samples[0]['sim'];inside=bool(np.all((data[:,0]>.25+4)&(data[:,0]<4.75)&(data[:,1]>-4.20)&(data[:,1]<-3.80)));upright=bool(np.min(data[:,3])>math.cos(math.radians(5)));on_floor=bool(np.max(np.abs(data[:,4]-.38))<.01);stable=bool(np.max(np.ptp(data[:,:3],axis=0))<.015)
 metrics.update({'observed_post_action_sim_seconds':duration,'all_samples_inside_container_with_radius_margin':inside,'all_samples_upright_within_5deg':upright,'all_samples_bottom_within_1cm_of_floor':on_floor,'position_peak_to_peak_m':np.ptp(data[:,:3],axis=0).tolist(),'minimum_upright_axis_abs_z':float(np.min(data[:,3])),'final_object':samples[-1],'physical_placement_verified':bool(retreat_completed and duration>=10 and inside and upright and on_floor and stable and floor_times and not finger_times)})
else:metrics['physical_placement_verified']=False
# Opening is verified separately from action status.
joint_values={}
for row in read('joint_states'):
 for name,value in zip(row['msg']['name'],row['msg']['position']):joint_values[name]=value
gripper=read('gripper_states')
if gripper:
 for name,value in zip(gripper[-1]['msg']['joint_names'],gripper[-1]['msg']['feedback']['positions']):joint_values[name]=value
metrics['final_finger_positions']={n:v for n,v in joint_values.items() if n.startswith('finger_')}
metrics['observed_finger_aperture_m']=.01+sum(metrics['final_finger_positions'].values()) if len(metrics['final_finger_positions'])==2 else None
metrics['fingers_observed_open']=len(metrics['final_finger_positions'])==2 and metrics['observed_finger_aperture_m']>=.075 and all(-.01<=v<=.061 for v in metrics['final_finger_positions'].values())
# Check physical hold until commanded opening and actual descent near support.
feedback=read('feedback');begin=min([x['wall'] for x in feedback if x['msg'].get('current_step')=='EXECUTE_PLACE']+[float('inf')])
opening=[x for x in gripper if x['wall']>begin and sum(x['msg']['reference']['positions'])>.0502 and max(x['msg']['reference']['velocities'] or [0])>.001]
held=[]
for packet in read('contacts'):
 names=[entity_name(c.get('collision1'))+' '+entity_name(c.get('collision2')) for c in packet['data'].get('contact',[]) if c.get('position')]
 if any('finger_left' in x and 'workpiece' in x for x in names) and any('finger_right' in x and 'workpiece' in x for x in names):held.append(packet['wall'])
hold_to_open=False;near_support=False
if opening:
 wall=opening[0]['wall'];prior=[w for w in held if w<=wall];age=wall-max(prior) if prior else None
 metrics['release_opening_observed_wall']=wall;metrics['bilateral_contact_age_at_opening_wall_seconds']=age;hold_to_open=age is not None and age<.3
 sample=min(read('poses_ground_truth'),key=lambda x:abs(x['wall']-wall));obj=next(x for x in sample['data'] if x['name']=='workpiece');q=obj['orientation'];axis=abs(1-2*(q.get('x',0)**2+q.get('y',0)**2));bottom=obj['position']['z']-.2*axis-.03*math.sqrt(max(0,1-axis*axis));near_support=abs(bottom-.38)<.015;metrics['actual_object_at_opening']={'position':obj['position'],'upright_axis_abs_z':axis,'bottom_m':bottom}
metrics['physical_hold_until_opening_verified']=hold_to_open;metrics['controlled_descent_near_container_floor_verified']=near_support
metrics['post_retreat_stable_upright_verified']=bool(metrics['physical_placement_verified'] and metrics['fingers_observed_open'])
clear_times=[x['wall'] for x in feedback if x['msg'].get('current_step')=='RETREAT_PLACE']
fully_open=[x['wall'] for x in gripper if opening and x['wall']>=opening[0]['wall'] and len(x['msg']['feedback']['positions'])==2 and min(x['msg']['feedback']['positions'])>=.055]
clear_start=min(clear_times) if clear_times else (min(fully_open) if fully_open else float('inf'))
robot_contact_after_clear=[];wall_contacts=[];unexpected_scene_contacts=[];carry_starts=[x['wall'] for x in feedback if x['msg'].get('current_step')=='RETREAT'];carry_start=min(carry_starts) if carry_starts else float('inf')
for packet in read('contacts'):
 for c in packet['data'].get('contact',[]):
  if not c.get('position'):continue
  names=entity_name(c.get('collision1'))+' '+entity_name(c.get('collision2'))
  if 'workpiece' not in names:continue
  if packet['wall']>=carry_start and 'mobile_manipulator::' not in names and not ('place_table::' in names and 'base_col' in names):unexpected_scene_contacts.append(names)
  if packet['wall']>=clear_start and 'mobile_manipulator::' in names:robot_contact_after_clear.append(packet['wall'])
  if packet['wall']>=begin and 'place_table::' in names and 'wall' in names:wall_contacts.append(packet['wall'])
metrics['clearance_verified_from_wall']=clear_start if math.isfinite(clear_start) else None
metrics['robot_contact_packets_after_release_clearance']=len(robot_contact_after_clear)
metrics['container_wall_contact_packets_during_placement']=len(wall_contacts)
metrics['unexpected_scene_contact_packets_after_lift']=len(unexpected_scene_contacts)
metrics['unexpected_scene_contact_pairs_after_lift']=sorted(set(unexpected_scene_contacts))
metrics['physical_placement_verified']=bool(metrics['post_retreat_stable_upright_verified'] and hold_to_open and near_support and math.isfinite(clear_start) and not robot_contact_after_clear and not wall_contacts and carry_starts and not unexpected_scene_contacts)
a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(metrics,indent=2)+'\n');print(json.dumps(metrics,indent=2))
