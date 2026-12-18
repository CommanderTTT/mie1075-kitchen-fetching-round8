"""Physical kitchen footprint regression: don't rotate beside the container rim."""
import unittest,json,math
from pathlib import Path
import numpy as np
from perception_stage2.docking import Docking
class DockingGeometry(unittest.TestCase):
 def setUp(self):
  self.controller=Docking.__new__(Docking)
  root=Path(__file__).resolve().parents[2]
  self.controller.boxes=json.loads((root/'src/mobile_manipulator_gazebo/config/kitchen_scene.json').read_text())['boxes']
 def test_final_dock_fits_but_container_interior_does_not(self):
  self.assertTrue(self.controller.footprint_safe(np.array([4.5,-3.18,-math.pi/2])))
  self.assertFalse(self.controller.footprint_safe(np.array([4.5,-4.,-math.pi/2])))
 def test_pickup_corridor(self):
  self.assertTrue(self.controller.footprint_safe(np.array([4.5,3.18,math.pi/2])))
  for yaw in np.linspace(-math.pi,math.pi,40):self.assertTrue(self.controller.footprint_safe(np.array([4.5,2.98,yaw])))
 def test_turn_outside_then_approach(self):
  for yaw in np.linspace(-math.pi,math.pi,40):self.assertTrue(self.controller.footprint_safe(np.array([4.5,-2.98,yaw])))
  self.assertFalse(self.controller.footprint_safe(np.array([4.5,-3.18,-math.pi/2+.4])))
if __name__=='__main__':unittest.main()
