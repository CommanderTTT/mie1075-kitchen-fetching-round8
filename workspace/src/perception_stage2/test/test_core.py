"""Geometry/safety regression tests; live sensor tests are separate evidence."""
import unittest
import cv2,numpy as np
from perception_stage2.core import color_candidates,process,rotation
class CoreTest(unittest.TestCase):
 def test_multiple_candidates(self):
  rgb=np.zeros((100,200,3),np.uint8)
  cv2.rectangle(rgb,(10,10),(35,80),(0,255,255),-1);cv2.rectangle(rgb,(100,10),(125,80),(0,255,255),-1)
  self.assertEqual(len(color_candidates(rgb,'yellow_cylinder')),2)
 def test_empty_and_invalid_depth(self):
  rgb=np.zeros((100,100,3),np.uint8);k=[100,0,50,0,100,50,0,0,1]
  self.assertEqual(process(rgb,np.ones((100,100)),k,np.eye(4),'yellow_cylinder')['status'],'NO_DETECTION')
  cv2.rectangle(rgb,(20,10),(40,90),(0,255,255),-1)
  self.assertFalse(process(rgb,np.full((100,100),np.nan),k,np.eye(4),'yellow_cylinder')['success'])
 def test_invalid_class(self):
  self.assertEqual(process(np.zeros((5,5,3),np.uint8),np.ones((5,5)),np.eye(3).ravel(),np.eye(4),'missing')['status'],'UNSUPPORTED_CLASS')
 def test_rotation_normalization(self):
  np.testing.assert_allclose(rotation([0,0,0,2]),np.eye(3))
  with self.assertRaises(ValueError):rotation([0,0,0,0])
if __name__=='__main__':unittest.main()
