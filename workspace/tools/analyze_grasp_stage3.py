#!/usr/bin/env python3
"""Offline evidence analysis. Simulator state is never supplied to control."""
import argparse,json,math,csv,re
import numpy as np
from stage3_evidence_time import align_packets
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]

def entity_name(entity):
    # Gazebo protobuf JSON entities are dictionaries, not hashable strings.
    if isinstance(entity,dict):return str(entity.get('name') or entity.get('id') or '')
    return str(entity or '')
def read(folder,name,default):
    path=folder/(name+'.json')
    if not path.exists():return default
    try:
        rows=json.loads(path.read_text())
        if name in ['contacts','poses_ground_truth'] and (folder/'clock.json').exists():rows=align_packets(rows,np.array(json.loads((folder/'clock.json').read_text())))
        return rows
    except json.JSONDecodeError:return default

def analyze(folder):
    assert folder.resolve().is_relative_to(ROOT), "Evidence writes must stay in dev"
    contacts=read(folder,'contacts',[]);pairs=set();both=[]
    for row in contacts:
        fingers=set()
        for contact in row.get('data',{}).get('contact',[]):
            a,b=entity_name(contact.get('collision1')),entity_name(contact.get('collision2'))
            pairs.add(tuple(sorted((a,b))))
            if 'workpiece' not in a+b:continue
            for finger in ['finger_left','finger_right']:
                if finger in a+b:fingers.add(finger)
        if len(fingers)==2:both.append(row['wall'])
    objects=[]
    for row in read(folder,'poses_ground_truth',[]):
        for item in row.get('data',[]):
            if item.get('name')!='workpiece':continue
            pos=item.get('position',{});q=item.get('orientation',{});zz=1-2*(q.get('x',0.)**2+q.get('y',0.)**2)
            z=pos.get('z',0.);bottom=z-(.20*abs(zz)+.03*math.sqrt(max(0.,1-zz*zz)))
            objects.append({'wall':row['wall'],'position':pos,'z':z,'bottom':bottom,'upright_axis_abs_z':abs(zz)})
    first=both[0] if both else None;after=[x for x in objects if first is not None and x['wall']>=first]
    feedback=read(folder,'feedback',[]);steps=sorted({x.get('msg',{}).get('current_step','') for x in feedback});phases=sorted({x.get('msg',{}).get('current_phase','') for x in feedback})
    outcome=read(folder,'outcome',{});action_success=bool(outcome.get('result') and outcome['result'].get('result',{}).get('success'))
    lifted=any(x['bottom']>.68 for x in after)
    final=objects[-1] if objects else None
    contacts_at_end=bool(final and both and final['wall']-both[-1]<.5)
    retreat_completed='RETREAT' in steps and (action_success or any('PLACE' in phase for phase in phases))
    place_start=min([r['wall'] for r in feedback if 'PLACE' in r.get('msg',{}).get('current_phase','')],default=None)
    held_after_retreat=contacts_at_end if place_start is None else any(abs(w-place_start)<.5 for w in both)
    placement=False
    if final and action_success and 'DETACH_PAYLOAD' in steps:
        p=final['position'];placement=4.22<p.get('x',0)<4.78 and -4.23<p.get('y',0)<-3.77 and abs(final['bottom']-.38)<.025 and final['upright_axis_abs_z']>.98
    plans=[]
    for filename in ['preflight_trajectories','execution_trajectories']:
        for trajectory in read(folder,filename,[]):
            j=trajectory['joint_trajectory'];n=len(j['joint_names']);pp=j['points'];complete=bool(pp) and all(len(p['positions'])==len(p['velocities'])==len(p['accelerations'])==n for p in pp)
            plans.append({'source':filename,'points':len(pp),'complete_position_velocity_acceleration':complete,'interpolation_given_splines':'quintic' if complete else 'inspect_fields','max_velocity':max([abs(v) for p in pp for v in p['velocities']]+[0.]),'max_acceleration':max([abs(v) for p in pp for v in p['accelerations']]+[0.])})
    reference_samples=[]
    for source in ['preflight_trajectories','execution_trajectories']:
        for number,trajectory in enumerate(read(folder,source,[])):
            j=trajectory['joint_trajectory']
            for point in j['points']:
                stamp=point['time_from_start'];seconds=stamp['sec']+stamp['nanosec']*1e-9
                for i,name in enumerate(j['joint_names']):
                    reference_samples.append([source,number,seconds,name,point['positions'][i],point['velocities'][i] if i<len(point['velocities']) else None,point['accelerations'][i] if i<len(point['accelerations']) else None])
    if reference_samples:
        with (folder/'trajectory_samples.csv').open('w',newline='') as stream:
            writer=csv.writer(stream);writer.writerow(['source','trajectory','time_s','joint','position_rad','velocity_rad_s','acceleration_rad_s2']);writer.writerows(reference_samples)
    position_errors=[];clocks=read(folder,'clock',[]);state_rows=read(folder,'poses_ground_truth',[])
    if clocks and state_rows:
        from scipy.spatial.transform import Rotation
        ct=np.array(clocks)
        for detection in read(folder,'perception',[]):
            if not detection.get('success') or detection.get('frame_id')!='base_link':continue
            stamp=detection['observation_stamp'];sim=stamp['sec']+stamp['nanosec']*1e-9;wall=float(np.interp(sim,ct[:,1],ct[:,0]))
            if first is not None and wall>=first:continue
            row=min(state_rows,key=lambda r:abs(r['wall']-wall));entities={x['name']:x for x in row['data']}
            if not {'workpiece','mobile_manipulator'}<=entities.keys():continue
            robot=entities['mobile_manipulator'];obj=entities['workpiece'];q=robot['orientation'];rotation=Rotation.from_quat([q.get(k,0.) for k in ['x','y','z','w']]).as_matrix();delta=np.array([obj['position'].get(k,0)-robot['position'].get(k,0) for k in ['x','y','z']]);truth=rotation.T@delta
            position_errors.append(float(np.linalg.norm(np.array(detection['position'])-truth)))
    text=(folder/'startup.log').read_text(errors='replace') if (folder/'startup.log').exists() else ''
    matches=re.findall(r'Starting execution loop for tree: .*?/(stage3_[a-z_]+\.xml)',text)
    mode=matches[-1] if matches else 'no mission started'
    return {'test_mode':mode,'pregrasp_rgbd_error_samples':len(position_errors),'pregrasp_rgbd_mean_error_m':float(np.mean(position_errors)) if position_errors else None,'pregrasp_rgbd_max_error_m':max(position_errors) if position_errors else None,'session':str(folder),'outcome':outcome,'contact_packets':len(contacts),'collision_pairs':[list(p) for p in sorted(pairs)],'both_fingers_contact_packets':len(both),'max_center_z_after_finger_contact':max([x['z'] for x in after],default=None),'max_bottom_z_after_finger_contact':max([x['bottom'] for x in after],default=None),'physical_lift_clear_of_support':lifted,'final_both_finger_contact':contacts_at_end,'retreat_requested':'RETREAT' in steps,'physical_lift_and_retreat_verified':bool(retreat_completed and lifted and held_after_retreat),'placement_phase_executed':any('PLACE' in p for p in phases),'final_placement_verified':placement,'final_object':final,'steps':steps,'trajectory_evidence':plans,'truth_usage':'offline evaluation only'}

def main():
    p=argparse.ArgumentParser();p.add_argument('--runtime',type=Path,default=Path('log/grasp_stage3/runtime'));p.add_argument('--output',type=Path,default=Path('log/grasp_stage3/analysis.json'));args=p.parse_args();assert args.output.resolve().is_relative_to(ROOT);rows=[analyze(f) for f in sorted(args.runtime.glob('session_*'))];args.output.parent.mkdir(parents=True,exist_ok=True);args.output.write_text(json.dumps(rows,indent=2)+'\n')
    for r in rows:print(json.dumps({k:r[k] for k in ['session','both_fingers_contact_packets','physical_lift_clear_of_support','physical_lift_and_retreat_verified','final_placement_verified']}))
if __name__=='__main__':main()
