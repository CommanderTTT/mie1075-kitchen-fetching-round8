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
trajectory=yaml.safe_load(Path(str(file).replace('_scene.yaml','_trajectory.yaml')).read_text())['joint_trajectory'];results=[]
for index,p in enumerate(trajectory['points']):
 req=GetStateValidity.Request();req.robot_state=copy.deepcopy(scene.robot_state);values=dict(zip(req.robot_state.joint_state.name,req.robot_state.joint_state.position));values.update(dict(zip(trajectory['joint_names'],p['positions'])));req.robot_state.joint_state.position=[float(values[n]) for n in req.robot_state.joint_state.name];r=call(GetStateValidity,'/check_state_validity',req)
 if not r.valid:results.append({'waypoint':index,'joint_positions':p['positions'],'contacts':message_to_ordereddict(r)['contacts']});break
result={'source_scene':str(file),'scope':'exact saved original-native plan,20mm radial/5mm axial inflation unchanged, no execution','first_invalid':results};(out/'padded_diagnosis.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2));n.destroy_node();rclpy.shutdown()
