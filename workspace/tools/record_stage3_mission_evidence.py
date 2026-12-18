#!/usr/bin/env python3
"""Passive target-request and GUI evidence. Publishes no robot commands."""
import argparse,json,os,subprocess,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('session',type=Path);a=p.parse_args();folder=a.session.resolve();assert folder.is_relative_to(ROOT)
env=json.loads((folder/'environment.json').read_text());os.environ.update({k:env[k] for k in ['ROS_DOMAIN_ID','ROS_HOME']});os.environ['ROS_LOG_DIR']=str(folder/'passive_evidence_ros');os.environ['FASTDDS_BUILTIN_TRANSPORTS']='UDPv4'
import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import String
rclpy.init();node=rclpy.create_node('stage3_e2e_passive_evidence',parameter_overrides=[Parameter('use_sim_time',value=True)]);requests=[];audit=[];last=0.;start=time.monotonic()
def receive(message):
 requests.append({'wall':time.monotonic(),'sim':node.get_clock().now().nanoseconds*1e-9,'requested_class':message.data});(folder/'target_requests.json').write_text(json.dumps(requests,indent=2)+'\n')
node.create_subscription(String,'/perception/request',receive,10)
try:
 while time.monotonic()-start<915 and not (folder/'outcome.json').exists() and not (folder/'result.json').exists():
  rclpy.spin_once(node,timeout_sec=.1)
  if time.monotonic()-last>5 and (folder/'gui_window.json').exists():
   window=json.loads((folder/'gui_window.json').read_text())['window'].split()[0];r=subprocess.run(['xwininfo','-id',window],capture_output=True,text=True,timeout=3);audit.append({'wall':time.monotonic(),'window':window,'viewable':'IsViewable' in r.stdout,'command_returncode':r.returncode});(folder/'gui_visibility_audit.json').write_text(json.dumps(audit,indent=2)+'\n');last=time.monotonic()
except KeyboardInterrupt:pass
finally:
 (folder/'target_requests.json').write_text(json.dumps(requests,indent=2)+'\n');node.destroy_node();rclpy.try_shutdown()
