"""One known-map routing checkpoint with measured laser AMCL correction.
No simulator truth, no pose reset, unchanged local-fit bounds and safety gates.
"""
import json,time,math
from pathlib import Path
from nav2_msgs.action import NavigateToPose
from std_srvs.srv import Trigger
class InitialNavigationCheckpoint:
 def __init__(self,node,folder,client,waypoint=(0.,2.5,0.),index=0,*,
              correction_service="/stage3/relocalize_route_checkpoint"):
  self.waypoint=list(waypoint);self.index=index;self.node=node;self.folder=Path(folder);self.client=client;self.correction=node.create_client(Trigger,correction_service);self.sent=None;self.result=None;self.handle=None;self.correct_future=None;self.correct_wall=None;self.nav_done_sim=None;self.start=time.monotonic();self.stationary=None;self.published=None;self.complete=False
 def evidence(self,event,**values):
  row={'event':event,'clock_sim':self.node.get_clock().now().nanoseconds*1e-9,'source':'initial_localization_checkpoint','require_hold':False,**values}
  with (self.folder/'navigation_events.jsonl').open('a') as f:f.write(json.dumps(row)+'\n');f.flush()
 def tick(self,odom,amcl):
  now=self.node.get_clock().now().nanoseconds*1e-9
  if time.monotonic()-self.start>120:
   if self.handle:self.handle.cancel_goal_async()
   raise ValueError('initial known-map checkpoint deadline')
  if self.sent is None:
   goal=NavigateToPose.Goal();goal.pose.header.frame_id='map';goal.pose.header.stamp=self.node.get_clock().now().to_msg();goal.pose.pose.position.x=self.waypoint[0];goal.pose.pose.position.y=self.waypoint[1];goal.pose.pose.orientation.z=math.sin(self.waypoint[2]/2);goal.pose.pose.orientation.w=math.cos(self.waypoint[2]/2);self.evidence('goal_sent',frame='map',position=self.waypoint[:2]+[0.],orientation_xyzw=[0.,0.,math.sin(self.waypoint[2]/2),math.cos(self.waypoint[2]/2)]);self.sent=self.client.send_goal_async(goal);return False
  if not self.sent.done():return False
  if self.result is None:
   self.handle=self.sent.result()
   if not self.handle.accepted:raise ValueError('known-map checkpoint Nav2 rejected')
   self.evidence('goal_accepted',goal_id=[int(v) for v in self.handle.goal_id.uuid]);self.result=self.handle.get_result_async();return False
  if not self.result.done():return False
  if self.nav_done_sim is None:
   result=self.result.result();self.evidence('result',result_code=int(result.status),goal_id=[int(v) for v in self.handle.goal_id.uuid]);self.nav_done_sim=now
   if result.status!=4:raise ValueError('known-map checkpoint Nav2 failed status '+str(result.status))
  if self.correct_future is None:
   if not odom:return False
   msg=odom[-1]['msg'];stamp=msg['header']['stamp'];st=stamp['sec']+stamp['nanosec']*1e-9;tw=msg['twist']['twist'];stationary=(st>=self.nav_done_sim and -.02<=now-st<.25 and math.hypot(tw['linear']['x'],tw['linear']['y'])<.005 and abs(tw['angular']['z'])<.01)
   if not stationary:self.stationary=None;return False
   if self.stationary is None:self.stationary=st;return False
   if st-self.stationary<.4:return False
   if not self.correction.service_is_ready():return False
   self.correct_wall=time.monotonic();self.correct_future=self.correction.call_async(Trigger.Request());return False
  if not self.correct_future.done():return False
  if not self.correct_future.result().success:raise ValueError('checkpoint laser correction rejected: '+self.correct_future.result().message)
  if self.published is None:
   records=list(self.folder.glob('laser_correction_*.json'));assert records,'missing measured correction evidence';record=max(records,key=lambda p:p.stat().st_mtime);self.published=json.load(open(record))['published'];self.evidence('laser_correction_verified',published_pose=self.published,raw_evidence=str(record),truth_used=False)
  if not amcl or amcl[-1]['wall']<=self.correct_wall:return False
  pose=amcl[-1]['msg']['pose']['pose'];q=pose['orientation'];yaw=math.atan2(2*(q['w']*q['z']+q['x']*q['y']),1-2*(q['y']**2+q['z']**2));err=math.hypot(pose['position']['x']-self.published[0],pose['position']['y']-self.published[1]);yawerr=abs(math.remainder(yaw-self.published[2],2*math.pi))
  if err>.05 or yawerr>.03:return False
  self.complete=True;(self.folder/('initial_navigation_checkpoint_'+str(self.index)+'.json')).write_text(json.dumps({'passed':True,'known_waypoint':self.waypoint,'checkpoint_index':self.index,'measured_correction':self.published,'fresh_amcl_position_difference_m':err,'fresh_amcl_yaw_difference_rad':yawerr,'wall_seconds':time.monotonic()-self.start,'truth_used':False,'policy':'actual Nav2 movement, stationary odometry, unchanged existing laser registration gates, measurement published to AMCL; no physical reset'},indent=2)+'\n');return True
