"""Stage3 transport keeps the held cylinder upright inside the base footprint."""
import unittest,subprocess,math
from pathlib import Path
import xml.etree.ElementTree as E
import numpy as np
from tools.analyze_stage3_placement import fk
ROOT=Path(__file__).resolve().parents[2]
class TransportGeometry(unittest.TestCase):
 def test_new_posture_preserves_original_and_fits_payload(self):
  robot=E.fromstring(subprocess.check_output(['xacro',str(ROOT/'src/mobile_manipulator_description/urdf/mobile_manipulator.gazebo.xacro')]))
  srdf=E.parse(ROOT/'src/mobile_manipulator_moveit_config/config/mobile_manipulator.srdf').getroot()
  def config(name):return {j.get('name'):float(j.get('value')) for j in srdf.find(f"group_state[@name='{name}']")}
  original=config('stowed');transport=config('stage3_transport');self.assertEqual(original['ur5e_wrist_3_joint'],0.)
  self.assertEqual(list(original.values()),[0.,-1.5708,1.5708,0.,0.,0.])
  self.assertGreater(abs(transport['ur5e_wrist_2_joint']),.5)
  t=fk(robot,transport);self.assertLess(t[2,0],-.999999)
  for height in [0.,.10]:
   centre=t[:3,3]+t[:3,2]*.035+t[:3,0]*height;self.assertLess(abs(centre[0])+.03,.505);self.assertLess(abs(centre[1])+.03,.36);self.assertGreater(centre[2]-.20,.60)
  for left,right in [(0.,.05),(.025,.025),(.05,0.)]:
   for name in ['finger_left','finger_right']:
    q={**transport,'finger_left_joint':left,'finger_right_joint':right};tip=fk(robot,q,tip=name);c=tip[:3,3]+tip[:3,2]*.03;extent=np.abs(tip[:3,:3])@np.array([.01,.005,.06]);self.assertLess(abs(c[0])+extent[0],.505);self.assertLess(abs(c[1])+extent[1],.36)
if __name__=='__main__':unittest.main()
