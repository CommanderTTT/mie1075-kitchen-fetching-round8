#!/usr/bin/env python3
"""Saved-only gripper/object motion comparison. Gazebo poses are evaluation-only."""
import argparse,json,xml.etree.ElementTree as E
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as R
from analyze_stage3_placement import fk
from stage3_evidence_time import align_packets
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('session',type=Path);p.add_argument('--end-wall',type=float);p.add_argument('--seconds',type=float,default=6.1);p.add_argument('--output',required=True,type=Path);a=p.parse_args();session=a.session.resolve();assert session.is_relative_to(ROOT) and a.output.resolve().is_relative_to(ROOT)
load=lambda n:json.loads((session/(n+'.json')).read_text())
end=a.end_wall if a.end_wall is not None else load('outcome')['finished_wall'];arm=load('controller_states');truth=align_packets(load('poses_ground_truth'),np.asarray(load('clock')));urdf=E.parse(session/'robot.urdf').getroot();rows=[]
for g in load('gripper_states'):
 if not end-a.seconds<=g['wall']<=end:continue
 controller=min(arm,key=lambda x:abs(x['wall']-g['wall']));tr=min(truth,key=lambda x:abs(x['wall']-g['wall']));entities={x['name']:x for x in tr['data']};b=entities['mobile_manipulator'];obj=entities['workpiece'];q=b.get('orientation',{});wb=np.eye(4);wb[:3,3]=[b['position'][k] for k in ['x','y','z']];wb[:3,:3]=R.from_quat([q.get(k,0 if k!='w' else 1) for k in ['x','y','z','w']]).as_matrix();tool=wb@fk(urdf,dict(zip(controller['msg']['joint_names'],controller['msg']['feedback']['positions'])));local=np.linalg.inv(tool)@np.array([*[obj['position'][k] for k in ['x','y','z']],1]);l,r=g['msg']['feedback']['positions'];stamp=g['msg']['header']['stamp'];rows.append(dict(wall=g['wall'],sim=stamp['sec']+stamp['nanosec']*1e-9,center=(l-r)/2,reference=g['msg']['reference']['positions'],physical_world=[obj['position'][k] for k in ['x','y','z']],physical_tool=local[:3].tolist(),tool_world=tool[:3,3].tolist(),left=l,right=r,truth_time_delta=tr['wall']-g['wall']))
assert len(rows)>1
result=dict(pose_time_basis='source stamp when recorded; legacy reception time otherwise',session=str(session.relative_to(ROOT)),evaluation_only=True,window_wall=[end-a.seconds,end],sample_count=len(rows),rows=rows)
for key in ['physical_world','physical_tool','tool_world','center','left','right']:result[key+'_peak_to_peak_m']=np.ptp([x[key] for x in rows],axis=0).tolist()
result['centre_vs_physical_tool_y_max_error_m']=max(abs(x['center']-x['physical_tool'][1]) for x in rows)
result['distinct_sim_timestamps']=len({x['sim'] for x in rows})
a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({k:v for k,v in result.items() if k!='rows'},indent=2))
