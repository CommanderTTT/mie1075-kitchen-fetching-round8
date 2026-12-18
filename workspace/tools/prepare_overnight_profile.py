#!/usr/bin/env python3
"""Optional v2 telemetry/evidence profile; no canonical physics/robot edits."""
import argparse,json,subprocess,sys,xml.etree.ElementTree as E,hashlib
from pathlib import Path
R=Path(__file__).resolve().parents[1];p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--rtf',type=float,default=1.,choices=[1.,1.5,2.]);p.add_argument('--release',action='store_true');p.add_argument('--clock-hz',type=int,choices=[0,200],default=0);a=p.parse_args();out=a.output.resolve();assert out.is_relative_to(R)
subprocess.run([sys.executable,str(R/'tools/prepare_stage4_performance.py'),'--output',str(out),'--profile','fast','--rtf',str(a.rtf)]+(['--release'] if a.release else []),check=True)
r=E.parse(out/'robot.urdf');removed=[];kept=[]
for parent in r.getroot().findall('gazebo'):
 for plugin in list(parent.findall("plugin[@name='gz::sim::systems::JointStatePublisher']")):
  names=[x.text for x in plugin.findall('joint_name')]
  if any(n.startswith('ur5e_') for n in names):removed.append(E.tostring(plugin,encoding='unicode'));parent.remove(plugin)
  else:kept.append(names);assert plugin.findtext('update_rate')=='100'
assert len(removed)==len(kept)==1
r.write(out/'robot.urdf',encoding='unicode',xml_declaration=True);f=out/'manifest.json';m=json.load(open(f));m['performance'].update(candidate_revision='overnight_v2_single_arm_source',arm_finger_joint_source='unchanged ros2_control JointStateBroadcaster100Hz only',wheel_caster_source='remaining Gazebo telemetry100Hz',removed_duplicate_arm_telemetry=removed,kept_base_telemetry_joint_names=kept,lean_evidence_observer=True,physical_properties_unchanged=True);m['performance']['robot_urdf_sha256']=hashlib.sha256((out/'robot.urdf').read_bytes()).hexdigest();m['performance']['ros_clock_publish_hz']=a.clock_hz or 'original every simulation step';m['performance']['candidate_revision']='overnight_v3_exact_clock200' if a.clock_hz else 'overnight_v2_single_arm_source';f.write_text(json.dumps(m,indent=2)+'\n')
print(out)
