#!/usr/bin/env python3
"""Exercise actual Docking method with injected observations, no robot commands."""
import sys,unittest,types
from pathlib import Path
from unittest.mock import patch
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src/perception_stage2'))
from perception_stage2.docking import Docking
from perception_stage2.checkpoint_geometry import CheckpointProposalError
from sensor_msgs.msg import LaserScan
class Fake:
 counter_observation_attempts=2;starts=delta=lens=None
 def __init__(self):self.n=0;self.entries=[];self.scans=[];self.published=False
 def hold_and_stow(self,**kw):pass
 def wait_stationary_base(self,*args):
  self.n+=1;self.scans=[]
  for _ in range(8):
   m=LaserScan();m.header.stamp.sec=100+self.n;m.header.frame_id='laser';m.angle_min=-1.;m.angle_increment=.01;m.ranges=[1.]*300;self.scans.append(m)
 def get_clock(self):return types.SimpleNamespace(now=lambda:types.SimpleNamespace(nanoseconds=(100+self.n)*10**9))
 def lookup_transform(self,*args):return None
 def get_parameter(self,*args):return types.SimpleNamespace(value=[6.55,2.3,0.])
 def footprint_safe(self,*args):return True
 def evidence(self,key,value):self.entries.append((key,value))
 def stationary_fit(self,proposal):return proposal,[],self.scans[-1].header.stamp
class Tests(unittest.TestCase):
 def row(self):return dict(quality=True,original_trust_region_interior=True,known_region=True,footprint_safe=True,first_hit_consistency={'passed':True},pose=[6.2,1.86,-.15],score=.0001)
 def test_exact_two_acquisitions_then_fresh3(self):
  f=Fake();error=CheckpointProposalError('checkpoint insufficient corroborating safe fit proposals',[self.row(),self.row()]);report={}
  with patch('perception_stage2.docking.planar',return_value=np.array([0,0,0.])),patch('perception_stage2.checkpoint_geometry.propose_checkpoint',side_effect=[error,(np.array([6.21,1.87,-.16]),report)]) as call:
   q,_,_=Docking.continuous_scan_proposal(f);self.assertEqual(call.call_count,2);self.assertEqual(report['observation_attempts'],2);self.assertEqual(sum(k=='counter_fresh_observation_requested' for k,_ in f.entries),1)
 def test_second_failure_never_third(self):
  f=Fake();error=CheckpointProposalError('checkpoint insufficient corroborating safe fit proposals',[self.row(),self.row()])
  with patch('perception_stage2.docking.planar',return_value=np.array([0,0,0.])),patch('perception_stage2.checkpoint_geometry.propose_checkpoint',side_effect=error) as call:
   self.assertRaises(CheckpointProposalError,Docking.continuous_scan_proposal,f);self.assertEqual(call.call_count,2)
if __name__=='__main__':unittest.main()
