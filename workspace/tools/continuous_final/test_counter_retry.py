#!/usr/bin/env python3
import copy,sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src/perception_stage2'))
from perception_stage2.counter_proposal_retry import weak_reference,verify_new_observation
from perception_stage2.checkpoint_geometry import CheckpointProposalError
class Tests(unittest.TestCase):
 def row(self,pose=None):return dict(quality=True,original_trust_region_interior=True,known_region=True,footprint_safe=True,first_hit_consistency={'passed':True},pose=pose or [6.2,1.86,-.15],score=.0001)
 def error(self,rows=None,reason='checkpoint insufficient corroborating safe fit proposals'):return CheckpointProposalError(reason,rows if rows is not None else [self.row(),self.row()])
 def test_two_coherent_only_request(self):self.assertEqual(weak_reference(self.error()).tolist(),[6.2,1.86,-.15])
 def test_one_reject(self):self.assertRaises(ValueError,weak_reference,self.error([self.row()]))
 def test_ambiguity_reject(self):self.assertRaises(ValueError,weak_reference,self.error([self.row(),self.row([6.3,1.86,-.15])]))
 def test_unsafe_reject(self):
  r=self.row();r['footprint_safe']=False;self.assertRaises(ValueError,weak_reference,self.error([self.row(),self.row(),r]))
 def test_unrelated_error_reject(self):self.assertRaises(ValueError,weak_reference,self.error(reason='checkpoint ambiguous distinct map-fit solutions'))
 def test_fresh_consistent(self):verify_new_observation([6.2,1.86,-.15],183.,[6.21,1.87,-.16],185.)
 def test_stale(self):self.assertRaises(ValueError,verify_new_observation,[0,0,0],183,[0,0,0],183)
 def test_epoch_reset(self):self.assertRaises(ValueError,verify_new_observation,[0,0,0],183,[0,0,0],1)
 def test_old_epoch(self):self.assertRaises(ValueError,verify_new_observation,[0,0,0],183,[0,0,0],200)
 def test_crossframe_disagrees(self):self.assertRaises(ValueError,verify_new_observation,[0,0,0],183,[.026,0,0],185)
 def test_nonfinite(self):self.assertRaises(ValueError,verify_new_observation,[0,0,0],183,[float('nan'),0,0],185)
 def test_body_quality_not_relaxed(self):
  rows=[self.row(),self.row()];rows[1]['quality']=False;self.assertRaises(ValueError,weak_reference,self.error(rows))
if __name__=='__main__':unittest.main()
