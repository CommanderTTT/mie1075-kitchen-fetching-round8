#!/usr/bin/env python3
"""Saved placement evidence only. No ROS, simulation or execution.

The inferred map->base transform is reconstructed from an already commanded
high-approach endpoint, not presented as a directly measured TF. Gazebo poses
are used solely for offline physical-model comparison.
"""
from pathlib import Path
import argparse,json,re,xml.etree.ElementTree as E
import numpy as np
from scipy.spatial.transform import Rotation as R
ROOT=Path(__file__).resolve().parents[1]

def fk(root,values,tip='ur5e_tool0'):
    joints={x.find('child').get('link'):x for x in root.findall('joint')}
    chain=[];link=tip
    while link!='base_footprint':
        joint=joints[link];chain.append(joint);link=joint.find('parent').get('link')
    result=np.eye(4)
    for joint in reversed(chain):
        step=np.eye(4);origin=joint.find('origin')
        if origin is not None:
            step[:3,3]=list(map(float,origin.get('xyz','0 0 0').split()))
            step[:3,:3]=R.from_euler('xyz',list(map(float,origin.get('rpy','0 0 0').split()))).as_matrix()
        result=result@step
        if joint.get('type') in ['revolute','continuous']:
            step=np.eye(4);step[:3,:3]=R.from_rotvec(np.array(list(map(float,joint.find('axis').get('xyz').split())))*values.get(joint.get('name'),0)).as_matrix();result=result@step
        elif joint.get('type')=='prismatic':
            step=np.eye(4);step[:3,3]=np.array(list(map(float,joint.find('axis').get('xyz').split())))*values.get(joint.get('name'),0);result=result@step
    return result

def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,default=ROOT/'log/grasp_stage3/placement_continuation/saved_analysis.json');a=p.parse_args();assert a.output.resolve().is_relative_to(ROOT)
    urdf=E.parse(ROOT/'log/grasp_stage3/integration_a/robot.urdf').getroot()
    prior=ROOT/'log/grasp_stage3/runtime/session_20261023_185951_678061'
    log=(prior/'startup.log').read_text();invalid=re.search(r'Invalid states at index locations: \[(.*?)\] out of (\d+)',log)
    trajectory=json.loads((prior/'display_trajectories.json').read_text())[-1]['trajectory'][0]['joint_trajectory']
    bt=fk(urdf,dict(zip(trajectory['joint_names'],trajectory['points'][-1]['positions'])))
    map_tool=np.eye(4);map_tool[:3,3]=[4.5,-4.,.90];map_tool[:3,:3]=R.from_quat([.5,.5,-.5,.5]).as_matrix();inferred=map_tool@np.linalg.inv(bt)
    # Physical red-container geometry is compared directly with the collision scene.
    world=E.parse(ROOT/'src/mobile_manipulator_gazebo/worlds/kitchen_stage1.sdf').getroot();model=world.find("world/model[@name='place_table']");origin=np.array(list(map(float,model.findtext('pose').split()))[:3]);scene=json.loads((ROOT/'src/mobile_manipulator_gazebo/config/kitchen_scene.json').read_text());boxes={x['id']:x for x in scene['boxes']}
    geometry=[]
    for collision in model.findall('link/collision'):
        name='place_table__'+collision.get('name');center=origin+np.array(list(map(float,collision.findtext('pose').split()))[:3]);size=list(map(float,collision.findtext('geometry/box/size').split()));box=boxes[name]
        geometry.append({'id':name,'gazebo_center':center.tolist(),'gazebo_size':size,'moveit_center':box['center'],'moveit_size':box['size'],'identical':bool(np.allclose(center,box['center'],atol=1e-12) and np.allclose(size,box['size'],atol=1e-12))})
    last=ROOT/'log/grasp_stage3/runtime/session_20261023_191217_639948';entities={v['name']:v for v in json.loads((last/'poses_ground_truth.json').read_text())[-1]['data']};robot=entities['mobile_manipulator'];q=robot['orientation'];physical_yaw=R.from_quat([q[k] for k in ['x','y','z','w']]).as_euler('xyz')[2]
    # Compare the older high-approach inferred transform with that session's physical base.
    old_robot=[x for x in json.loads((prior/'poses_ground_truth.json').read_text())[-1]['data'] if x['name']=='mobile_manipulator'][0]
    old_position=np.array([old_robot['position'][k] for k in ['x','y','z']]);offset=old_position-inferred[:3,3]
    js=json.loads((last/'joint_states.json').read_text())[-1]['msg'];base_tool=fk(urdf,dict(zip(js['name'],js['position'])));world_base=np.eye(4);world_base[:3,3]=[robot['position'][k] for k in ['x','y','z']];world_base[:3,:3]=R.from_quat([q[k] for k in ['x','y','z','w']]).as_matrix();world_tool=world_base@base_tool;obj=entities['workpiece'];actual_local=np.linalg.inv(world_tool)@np.array([*[obj['position'][k] for k in ['x','y','z']],1.])
    result={'invalid_descent_waypoint_indices_zero_based':[int(x) for x in invalid.group(1).split()],'descent_state_count':int(invalid.group(2)),'collision_pair':['ur5e_forearm_link','place_table__north_wall_col'],'failed_lin_joint_samples_saved':False,'reconstruction_limit':'Original validation log preserves indices but not all rejected joint samples; inferred endpoint TF is not a direct TF recording.','container_geometry':geometry,'container_opening_world':{'x':[4.22,4.78],'y':[-4.23,-3.77],'floor_z':.38,'rim_top_z':.60},'inferred_older_map_base':{'translation':inferred[:3,3].tolist(),'quaternion':R.from_matrix(inferred[:3,:3]).as_quat().tolist()},'older_actual_base_minus_inferred_translation':offset.tolist(),'latest_actual_base_world':[robot['position']['x'],robot['position']['y'],float(physical_yaw)],'latest_actual_horizontal_distance_to_release_m':float(np.hypot(robot['position']['x']-4.5,robot['position']['y']+4.)),'latest_payload_center_tool_from_ground_truth_evaluation_only':actual_local[:3].tolist(),'fixed_payload_model_center_tool':[0,0,.03],'truth_use':'offline analysis only; never a runtime target or correction'}
    a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(result,indent=2)+'\n');print(a.output)
if __name__=='__main__':main()
