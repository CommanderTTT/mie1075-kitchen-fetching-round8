#!/usr/bin/env python3
"""Cancel the specific owned action recorded by this experiment, never other domains."""
import argparse,json,os,time
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--reason',required=True);a=p.parse_args();r=Path(json.load(open(a.output/'session.json'))['session']);os.environ.update(json.load(open(r/'environment.json')));events=[json.loads(x) for x in (r/'continuous_events.jsonl').read_text().splitlines()];goal=next(x['goal_id'] for x in reversed(events) if x['event']=='action_accepted');(r/'evaluation_abort.json').write_text(json.dumps({'reason':a.reason,'wall_unix':time.time(),'specific_goal_uuid':goal,'intervention':'cancel owned action; not autonomous success'},indent=2))
import rclpy
from action_msgs.srv import CancelGoal
from rosidl_runtime_py.convert import message_to_ordereddict
rclpy.init();n=rclpy.create_node('continuous_owned_action_abort');c=n.create_client(CancelGoal,'/pick_place_mission/_action/cancel_goal');assert c.wait_for_service(timeout_sec=5);q=CancelGoal.Request();q.goal_info.goal_id.uuid=goal;f=c.call_async(q);rclpy.spin_until_future_complete(n,f,timeout_sec=5);assert f.done();(r/'evaluation_abort_response.json').write_text(json.dumps(message_to_ordereddict(f.result()),indent=2));n.destroy_node();rclpy.shutdown()
