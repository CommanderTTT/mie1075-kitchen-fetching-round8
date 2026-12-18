#!/usr/bin/env python3
"""Regression for delayed Gazebo contact packets crossing a retreat boundary."""
import unittest
import numpy as np
from stage3_evidence_time import align_packets
class SourceTimeTest(unittest.TestCase):
 def test_delayed_contact_is_not_post_retreat(self):
  clock=np.array([[100.,50.],[110.,60.]])
  raw={'wall':108.,'data':{'header':{'stamp':{'sec':'54','nsec':500000000}},'contact':[]}}
  fixed=align_packets([raw],clock)[0]
  self.assertLess(fixed['wall'],106.) # retreat started at sim56
  self.assertEqual(fixed['received_wall'],108.)
  self.assertEqual(fixed['source_sim'],54.5)
  self.assertEqual(raw['wall'],108.) # raw evidence not mutated
 def test_pose_header_and_legacy_record(self):
  clock=np.array([[100.,50.],[110.,60.]])
  pose={'wall':108.,'header':{'stamp':{'sec':'55'}},'data':[]}
  self.assertEqual(align_packets([pose],clock)[0]['wall'],105.)
  legacy={'wall':108.,'data':[]}
  self.assertEqual(align_packets([legacy],clock)[0],legacy)
if __name__=='__main__':unittest.main()
