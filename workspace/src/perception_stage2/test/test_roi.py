"""ROI association safety: duplicates merge; separate objects remain ambiguous."""
import unittest
import cv2,numpy as np
from perception_stage2.roi import RefinedDetector

class RoiTest(unittest.TestCase):
    def setUp(self):
        self.image=np.zeros((100,200,3),np.uint8)
        cv2.rectangle(self.image,(20,10),(45,85),(0,255,255),-1)
        cv2.rectangle(self.image,(120,10),(145,85),(0,255,255),-1)
    def detector(self,boxes):
        return lambda image,requested:[{'class':requested,'confidence':.9-i*.05,'bbox':b} for i,b in enumerate(boxes)]
    def test_duplicate_and_distinct_instances(self):
        detector=RefinedDetector(self.detector([[17,7,32,82],[18,8,31,80],[117,7,32,82]]))
        result=detector(self.image,'yellow_cylinder')
        self.assertEqual(len(result),2)
        self.assertFalse(np.any((result[0]['mask']>0)&(result[1]['mask']>0)))
    def test_no_global_color_fallback(self):
        detector=RefinedDetector(self.detector([[60,10,30,70]]))
        self.assertEqual(detector(self.image,'yellow_cylinder'),[])
    def test_invalid_depth_is_not_fabricated(self):
        detector=RefinedDetector(self.detector([[17,7,32,82]]),'depth')
        detector.depth=np.full(self.image.shape[:2],np.nan)
        self.assertEqual(detector(self.image,'yellow_cylinder'),[])
if __name__=='__main__':unittest.main()
