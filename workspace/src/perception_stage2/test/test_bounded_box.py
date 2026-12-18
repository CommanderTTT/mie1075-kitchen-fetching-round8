"""Partial information must yield a bounded center, not invented missing corners."""
import unittest,numpy as np
from perception_stage2.bounded_box import bounded_top
from perception_stage2.active_geometry import cuboid_top
from perception_stage2.blue_view_policy import choose_view
class BoundedBoxTest(unittest.TestCase):
 def data(self):
  depth=np.full((240,320),np.nan,np.float32);mask=np.zeros((240,320),np.uint8);depth[70:171,110:211]=.46;mask[70:171,110:211]=255;k=np.array([460,0,160,0,460,120,0,0,1.]);t=np.diag([1.,-1.,-1.,1.]);t[2,3]=1.2;return {'class':'blue_box','mask':mask},depth,k,t
 def test_missing_corner_has_bounded_solution(self):
  c,d,k,t=self.data()
  for y in range(70,105):c['mask'][y,110:145-(y-70)]=0
  with self.assertRaises(ValueError):cuboid_top(c,d,k,t)
  p=bounded_top(c,d,k,t);np.testing.assert_allclose(p['position'],[0,0,.67],atol=.003);self.assertLessEqual(p['position_uncertainty_m'],.010)
 def test_side_strip_cannot_define_center(self):
  c,d,k,t=self.data();c['mask'][:,145:]=0
  with self.assertRaises(ValueError):bounded_top(c,d,k,t)
 def test_empty_geometry_rejected(self):
  c,d,k,t=self.data();d[:]=np.nan
  with self.assertRaises(ValueError):bounded_top(c,d,k,t)
 def test_bounded_view_budget_and_no_repeat(self):
  views=[{'id':i} for i in [58,55,51]]
  self.assertEqual(choose_view(views,[],[0]*6)[0],55)
  self.assertEqual(choose_view(views,[55],[0]*6)[0],58)
  self.assertIsNone(choose_view(views,[55,58],[0]*6)[0])
if __name__=='__main__':unittest.main()
