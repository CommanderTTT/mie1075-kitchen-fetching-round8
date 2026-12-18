#!/usr/bin/env python3
"""Replay saved pure-turn scans/odometry; truth only evaluates output afterwards."""
import argparse,json,os
from pathlib import Path
import numpy as np
import rclpy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TransformStamped
from rosidl_runtime_py.set_message import set_message_fields
from perception_stage2.docking import Docking,planar,predict_odometry
ROOT=Path(__file__).resolve().parents[1];p=argparse.ArgumentParser();p.add_argument('session',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args();assert a.output.resolve().is_relative_to(ROOT)
rclpy.init(args=['--ros-args','-p','use_sim_time:=true','-p','scene_file:='+str(ROOT/'src/mobile_manipulator_gazebo/config/kitchen_scene.json')]);node=Docking();tfs=json.loads((a.session/'tf_snapshots.json').read_text());scans=json.loads((a.session/'laser_scans.json').read_text());poses=json.loads((a.session/'poses_ground_truth.json').read_text());trace=json.loads(next(a.session.glob('precision_pickup_*.json')).read_text())['samples'];rows=[]
def odom(w):
 tf=min(tfs,key=lambda x:abs(x['wall']-w))['transforms']['odom<-base_footprint'];m=TransformStamped();set_message_fields(m,tf);return planar(m)
previous=None;q=None
for item in trace:
 if item['phase']!='outer' or item['linear']!=0 or abs(item['angular'])<.01:continue
 if previous is None:
  q=np.array(item['pose']);previous=odom(item['wall']);continue
 current=odom(item['wall']);prediction=predict_odometry(q,previous,current);record=min(scans,key=lambda x:abs(x['wall']-item['wall']));m=LaserScan();set_message_fields(m,record['msg']);m.header.stamp.sec=m.header.stamp.nanosec=0;tf=min(tfs,key=lambda x:abs(x['wall']-record['wall']))['transforms']['base_footprint<-front_laser_link'];fixed=TransformStamped();set_message_fields(fixed,tf);fixed.header.stamp.sec=fixed.header.stamp.nanosec=0;node.buffer.set_transform_static(fixed,'saved_extrinsic');q,fit=node.fit_scan(m,prediction,lock_position=True);previous=current
 # Truth enters only the evaluation below, after this scan has been estimated.
 body=next(v for v in min(poses,key=lambda x:abs(x['wall']-item['wall']))['data'] if v['name']=='mobile_manipulator');truth=np.array([body['position']['x'],body['position']['y']]);rows.append({'estimated':q.tolist(),'error_m':float(np.linalg.norm(q[:2]-truth)),'old_error_m':float(np.linalg.norm(np.array(item['pose'])[:2]-truth)),'fit':fit})
assert rows and max(x['error_m'] for x in rows)<.035
result={'samples':rows,'max_position_error_m':max(x['error_m'] for x in rows),'old_max_position_error_m':max(x['old_error_m'] for x in rows),'truth_used_for_estimation':False,'published_commands':False};a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(result,indent=2)+'\n');print({k:v for k,v in result.items() if k!='samples'});node.destroy_node();rclpy.try_shutdown()
