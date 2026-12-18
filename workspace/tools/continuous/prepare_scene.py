#!/usr/bin/env python3
"""One fresh continuous scene; recording camera is observation-only."""
import argparse,json,os,subprocess,sys,xml.etree.ElementTree as E,hashlib
from pathlib import Path
import yaml
R=Path(__file__).resolve().parents[2]
p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--layout',choices=['A','B'],default='A');a=p.parse_args()
subprocess.run([sys.executable,str(R/'tools/prepare_three_object_scene.py'),'--output',str(a.output),'--target','salt_jar','--arrangement',a.layout,'--mode','mission'],check=True)
# The optimizer consumes complete OccupancyGrid snapshots at their source stamp.
# Keep the existing 1 Hz costmap publication and request full snapshots.
nav_path=a.output/'nav2_params.yaml'
nav=yaml.safe_load(nav_path.read_text())
nav['global_costmap']['global_costmap']['ros__parameters']['always_send_full_costmap']=True
nav_path.write_text(yaml.safe_dump(nav,sort_keys=False))
f=a.output/'world.sdf';raw=f.read_bytes();(a.output/'world_without_recording.sdf').write_bytes(raw);tree=E.fromstring(raw);w=tree.find('world');before=E.tostring(w)
m=E.SubElement(w,'model',name='recording_spectator');E.SubElement(m,'static').text='true';E.SubElement(m,'pose').text='1.2 0 10.8 0 1.5707963267948966 1.5707963267948966';link=E.SubElement(m,'link',name='camera_link');s=E.SubElement(link,'sensor',name='recording_overview',type='camera');E.SubElement(s,'always_on').text='1';E.SubElement(s,'update_rate').text='25';E.SubElement(s,'topic').text='/recording/overview';cam=E.SubElement(s,'camera');E.SubElement(cam,'horizontal_fov').text='1.3962634';im=E.SubElement(cam,'image');E.SubElement(im,'width').text='1280';E.SubElement(im,'height').text='720';E.SubElement(im,'format').text='R8G8B8';cl=E.SubElement(cam,'clip');E.SubElement(cl,'near').text='.1';E.SubElement(cl,'far').text='100'
w.remove(m);assert E.tostring(w)==before;w.append(m);
audit=[]
for model in w.findall('model'):
 model_name=model.get('name')
 if model.findtext('static') not in ['true','1'] or model_name=='ground_plane':continue
 for link in model.findall('link'):
  for collision_element in link.findall('collision'):
   collision=collision_element.get('name');name='continuous_audit_'+collision;topic='/world/simple_maze/model/'+model_name+'/link/'+link.get('name')+'/sensor/'+name+'/contact'
   sensor=E.SubElement(link,'sensor',name=name,type='contact');E.SubElement(sensor,'always_on').text='true';E.SubElement(sensor,'update_rate').text='1000';E.SubElement(sensor,'topic').text=topic;contact=E.SubElement(sensor,'contact');E.SubElement(contact,'collision').text=collision
   audit.append({'model':model_name,'link':link.get('name'),'collision':collision,'topic':topic,'role':'evaluation-only; one sensor per collision per installed SDF schema; never control','update_rate_sim_hz':1000})
assert len(audit)==77,'Review actual static collision inventory before changing coverage'

import copy
clean=copy.deepcopy(w);clean.remove(clean.find("model[@name='recording_spectator']"))
for link in clean.findall('model/link'):
 for sensor in list(link.findall('sensor')):
  if sensor.get('name','').startswith('continuous_audit_'):link.remove(sensor)
assert E.tostring(clean)==before,'Recording/audit additions changed original world geometry'
clock_mode=os.environ.get('MIE1075_R3_CLOCK_MODE','external')
if clock_mode not in ('external','native'):
 raise ValueError('Unsupported task clock mode: '+clock_mode)
if clock_mode=='native':
 plugin_path=R/'build/stage4_timing/libmie1075_native_clock.so'
 if not plugin_path.is_file():
  raise FileNotFoundError(plugin_path)
 clock_plugin=E.SubElement(w,'plugin',name='mie1075::NativeSimulationClock',filename=str(plugin_path))
 E.SubElement(clock_plugin,'source_topic').text='/world/'+w.get('name')+'/clock'
evidence_library=R/'build/stage4_timing/libmie1075_native_physical_evidence.so'
if not evidence_library.is_file():
 raise FileNotFoundError(evidence_library)
native_evidence=E.SubElement(w,'plugin',name='mie1075::NativePhysicalEvidence',filename=str(evidence_library))
E.SubElement(native_evidence,'expected_environment_sensor_count').text=str(len(audit))
native_payload_contact=os.environ.get('MIE1075_R8_NATIVE_PAYLOAD_CONTACT')=='1'
E.SubElement(native_evidence,'native_payload_contact').text=str(native_payload_contact).lower()
f.write_bytes(E.tostring(tree,encoding='utf-8',xml_declaration=True))
(a.output/'continuous_delivery_targets.yaml').write_bytes((R/'config/continuous_delivery_targets.yaml').read_bytes())
mf=json.loads((a.output/'manifest.json').read_text());mf.update(clock_mode=clock_mode,native_payload_contact=native_payload_contact,native_physical_evidence="ecm_contacts_and_finger_positions_v1",evaluation_only_contact_sensors=audit,continuous_mode=True,continuous_targets=str(a.output.resolve()/'continuous_delivery_targets.yaml'),recording_only={'camera_pose':[1.2,0,10.8,0,1.5707963267948966,1.5707963267948966],'resolution':[1280,720],'wall_clock_encoder_fps':25,'original_world_sha256':hashlib.sha256(raw).hexdigest(),'original_world_geometry_unchanged_after_diagnostic_additions':True});(a.output/'manifest.json').write_text(json.dumps(mf,indent=2)+'\n')
