#!/usr/bin/env python3
"""Replay recorded laser/TF through the runtime docking node, no pose publication.
Original sensor samples; ROS timestamps shifted to frozen zero for replay only.
"""
import json,sys
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import rclpy
from std_srvs.srv import Trigger
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TransformStamped
from rosidl_runtime_py.set_message import set_message_fields
from perception_stage2.docking import Docking
ROOT=Path(__file__).resolve().parents[1];session=Path(sys.argv[1]);scene=ROOT/'src/mobile_manipulator_gazebo/config/kitchen_scene.json'
rclpy.init(args=['--ros-args','-p','use_sim_time:=true','-p','scene_file:='+str(scene)]);node=Docking();published=[];node.pub=SimpleNamespace(publish=published.append)
for row in json.loads((session/'laser_scans.json').read_text())[-8:]:
 msg=LaserScan();set_message_fields(msg,row['msg']);msg.header.stamp.sec=msg.header.stamp.nanosec=0;node.scans.append(msg)
last=json.loads((session/'tf_snapshots.json').read_text())[-1]
for key in ['map<-base_footprint','base_footprint<-front_laser_link']:
 msg=TransformStamped();set_message_fields(msg,last['transforms'][key]);msg.header.stamp.sec=msg.header.stamp.nanosec=0;node.buffer.set_transform_static(msg,'recorded_replay')
traces=list(session.glob('precision_dock_*.json'))
if traces and '--cold' not in sys.argv:
 node.reference=np.array(json.loads(traces[-1].read_text())['last_estimate'])
response=node.correct(Trigger.Request(),Trigger.Response());assert response.success and len(published)==1,response.message
pose=published[0].pose.pose;fit=[pose.position.x,pose.position.y];truth=[x for x in json.loads((session/'poses_ground_truth.json').read_text())[-1]['data'] if x['name']=='mobile_manipulator'][0]['position'];error=float(np.linalg.norm(np.array(fit)-[truth['x'],truth['y']]))
# Ground truth enters only this separate evaluation after inference has completed.
assert error<.015,error
print(json.dumps({'replay_pass':True,'simulator_truth_used_by_localizer':False,'published_to_ros':False,'inferred_xy':fit,'offline_position_error_m':error,'stamp_shift_for_replay_only':True},indent=2));node.destroy_node();rclpy.try_shutdown()
