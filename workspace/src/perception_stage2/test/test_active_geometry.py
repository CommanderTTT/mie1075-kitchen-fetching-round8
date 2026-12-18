"""Observable cuboid top, missing face, and timestamp/frame-safe fusion regression."""
import unittest,numpy as np
from perception_stage2.active_geometry import cuboid_top,MultiViewFusion
class ActiveGeometryTest(unittest.TestCase):
 def face(self,clipped=False):
  # Calibrated downward optical camera at1.2m, known box top at.74m.
  depth=np.full((240,320),np.nan,np.float32);mask=np.zeros((240,320),np.uint8);k=np.array([460,0,160,0,460,120,0,0,1.]);depth[70:171,110:211]=.46;mask[70:171,110:211]=255
  if clipped:mask[:,160:]=0
  t=np.diag([1.,-1.,-1.,1.]);t[2,3]=1.2
  return {'class':'blue_box','mask':mask},depth,k,t
 def test_complete_top_estimates_center_without_axial_height(self):
  c,d,k,t=self.face();p=cuboid_top(c,d,k,t);np.testing.assert_allclose(p['position'],[0,0,.67],atol=.003);self.assertTrue(p['orientation_valid']);self.assertEqual(p['height_inferred_from'],'verified_cuboid_top')
 def test_partial_top_rejected(self):
  with self.assertRaises(ValueError):cuboid_top(*self.face(True))
 def test_invalid_depth_rejected(self):
  c,d,k,t=self.face();d[:]=np.nan
  with self.assertRaises(ValueError):cuboid_top(c,d,k,t)
 def test_fusion_rejects_stale_conflict_and_camera_frame(self):
  f=MultiViewFusion();r={'success':True,'requested_class':'blue_box','position':[1.,0.,0.],'position_uncertainty_m':.01}
  self.assertEqual(f.add(r,0.,'map',20.,'a')['status'],'STALE_VIEW')
  self.assertEqual(f.add(r,20.,'wrist_camera_link',20.,'a')['status'],'UNSUPPORTED_FUSION_FRAME')
  self.assertEqual(f.add(r,20.,'map',20.,'a')['status'],'NEED_DISTINCT_VIEWS')
  self.assertEqual(f.add(r,21.,'map',21.,'a')['status'],'NEED_DISTINCT_VIEWS')
  self.assertTrue(f.add(r,22.,'map',22.,'b')['success'])
  self.assertEqual(f.add(dict(r,position=[1.2,0,0]),23.,'map',23.,'c')['status'],'INCONSISTENT_VIEWS')
if __name__=='__main__':unittest.main()
