#!/usr/bin/env python3
"""Generate optional fixtures; canonical world, robot and physics stay untouched."""
import argparse,json,subprocess,sys,hashlib,shutil,xml.etree.ElementTree as E
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--profile',choices=['original','cameras_off','fast'],required=True);p.add_argument('--rtf',type=float,choices=[1.,1.5,2.],default=1.);p.add_argument('--release',action='store_true');p.add_argument('--no-timing-probe',action='store_true');a=p.parse_args();out=a.output.resolve();assert out.is_relative_to(ROOT) and not out.exists()
cmd=[sys.executable,str(ROOT/('tools/prepare_stage3_release_fixture.py' if a.release else 'tools/prepare_grasp_scene.py')),'--output',str(out)]
if not a.release:cmd+=['--integration','--dx','-.04','--dy','-.02']
subprocess.run(cmd,check=True);tree=E.parse(out/'world.sdf');world=tree.getroot().find('world');manifest=json.load(open(out/'manifest.json'));manifest.update(method='baseline',weights='',python_prefix='')
# Root order is semantically meaningful for same-priority Update systems (gz-sim System.hh).
physics=next(x for x in world.findall('plugin') if x.get('name')=='gz::sim::systems::Physics');idx=list(world).index(physics);lib=ROOT/'build/stage4_timing/libstage4_timing_probe.so'
if not a.no_timing_probe:assert lib.is_file()
if not a.no_timing_probe:
 world.insert(idx,E.Element('plugin',filename=str(lib),name='stage4::PhysicsBefore'));world.insert(idx+2,E.Element('plugin',filename=str(lib),name='stage4::PhysicsAfter'))
removed=[]
if a.profile!='original':
 for name in ['overview_camera','pick_camera','place_camera']:
  model=world.find(f"model[@name='{name}']");assert model is not None
  for link in model.findall('link'):
   for sensor in list(link.findall('sensor')):removed.append(name+'/'+sensor.get('name'));link.remove(sensor)
# Default original has no <physics>: first measured baseline confirms its actual .001s step.
# Explicit non-default targets preserve measured timestep and all solver/contact settings.
if a.rtf!=1.:
 assert world.find('physics') is None
 q=E.SubElement(world,'physics',name='stage4_target_rate',type='ignored');E.SubElement(q,'max_step_size').text='.001';E.SubElement(q,'real_time_factor').text=str(a.rtf)
manifest['performance']={'profile':a.profile,'requested_rtf':a.rtf,'max_step_size_change':False,'observation_sensors_omitted':removed,'pointcloud_bridges_lazy':a.profile=='fast','instrumentation':'Read-only Update probes loaded immediately adjacent to Physics at default priority0; brackets Physics Update, not all Gazebo processing','server_only':True,'physics_properties_unchanged':True,'formal_server_reuse':False}
tree.write(out/'world.sdf',encoding='unicode',xml_declaration=True);(out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
# Only the redundant Gazebo state telemetry publication period changes.
# Actual ros2_control100Hz, dynamics, sensors and their rates remain unchanged.
robot=E.parse(out/'robot.urdf');publishers=robot.getroot().findall("gazebo/plugin[@name='gz::sim::systems::JointStatePublisher']")
if a.profile=='fast':
 assert publishers
 for publisher in publishers:
  assert publisher.find('update_rate') is None
  E.SubElement(publisher,'update_rate').text='100'
 robot.write(out/'robot.urdf',encoding='unicode',xml_declaration=True)
manifest['performance']['joint_publisher_instances']=len(publishers)
manifest['performance']['candidate_revision']='all_publishers_lazy_clouds_v4'
shutil.copy2(ROOT/'config/stage4/fast_image_bridge.yaml',out/'bridge_config.yaml')
manifest['performance']['gazebo_joint_state_publish_hz']=100 if a.profile=='fast' else 'every physics iteration (default)'
manifest['performance']['robot_urdf_sha256']=hashlib.sha256((out/'robot.urdf').read_bytes()).hexdigest();(out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
print(out)
