#!/usr/bin/env python3
"""No-motion exact saved-native-plan padded-scene collision diagnosis."""
import json,os,copy,yaml
from pathlib import Path
import rclpy
from moveit_msgs.msg import PlanningScene
from moveit_msgs.srv import ApplyPlanningScene,GetStateValidity
from rosidl_runtime_py.set_message import set_message_fields
from rosidl_runtime_py.convert import message_to_ordereddict
R=Path(__file__).resolve().parents[1];source=(R/os.environ['PLACE_REPLAY_SESSION']).resolve();out=Path(os.environ['PLACE_PROBE_OUTPUT']);file=sorted(source.glob('native_check_*_scene.yaml'))[-1]
def fix(v):
 if isinstance(v,dict):return {k:(ord(x) if k=='operation' and isinstance(x,str) else fix(x)) for k,x in v.items()}
 if isinstance(v,list):return [fix(x) for x in v]
 return v
scene=PlanningScene();set_message_fields(scene,fix(yaml.safe_load(file.read_text())));scene.is_diff=False
report=json.load(open(Path(str(file).replace('_scene.yaml','.json'))));already=report.get('payload_radial_padding_m',0.)>0
for body in scene.robot_state.attached_collision_objects:
 if body.object.id=='target_payload' and not already:
  for p in body.object.primitives:p.dimensions[0]+=.010;p.dimensions[1]+=.020
rclpy.init();n=rclpy.create_node('padded_transfer_diagnosis')
def call(typ,name,q):
 c=n.create_client(typ,name);assert c.wait_for_service(timeout_sec=10);f=c.call_async(q);rclpy.spin_until_future_complete(n,f,timeout_sec=10);assert f.done();return f.result()
q=ApplyPlanningScene.Request();q.scene=scene;assert call(ApplyPlanningScene,'/apply_planning_scene',q).success
names=['ur5e_'+n+'_joint' for n in ['shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3']];rows=[]
for q4 in [.2,.4,.6,.8,1.2]:
 for q5 in [-2.6,-2.2,-1.9,-1.7,-1.5,-1.2,-.8,-.4]:
  req=GetStateValidity.Request();req.robot_state=copy.deepcopy(scene.robot_state);values=dict(zip(req.robot_state.joint_state.name,req.robot_state.joint_state.position));values.update(dict(zip(names,[-.498901,-q4-.154194,.154194,q4,q5,-1.5707963267948966])));req.robot_state.joint_state.position=[float(values[n]) for n in req.robot_state.joint_state.name];r=call(GetStateValidity,'/check_state_validity',req);pairs=[[c.contact_body_1,c.contact_body_2] for c in r.contacts];rows.append({'q4':q4,'q5':q5,'whole_state_valid':r.valid,'forearm_payload_contact_reported':any(set(p)=={'target_payload','ur5e_forearm_link'} for p in pairs),'all_contacts':message_to_ordereddict(r)['contacts']})
result={'source_scene':str(file),'no_execution':True,'scope':'isolated intrinsic-pair diagnostic only, other full-world collisions are retained and reported; clear pair is NOT a path or state safety qualification','rows':rows};(out/'wrist_clearance_grid.json').write_text(json.dumps(result,indent=2)+'\n');print([(q, [r['q5'] for r in rows if r['q4']==q and not r['forearm_payload_contact_reported']]) for q in [.2,.4,.6,.8,1.2]])
n.destroy_node();rclpy.shutdown()
