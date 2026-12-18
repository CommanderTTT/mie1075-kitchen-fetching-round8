import importlib.util,tempfile,json,unittest
from pathlib import Path
spec=importlib.util.spec_from_file_location('grasp_analysis',Path(__file__).resolve().parents[1]/'analyze_grasp_stage3.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
class EvidenceTests(unittest.TestCase):
 def test_entity_dict_and_string(self):
  self.assertEqual(m.entity_name({'name':'workpiece::link::col','id':'57'}),'workpiece::link::col')
  self.assertEqual(m.entity_name('finger_left'),'finger_left')
  self.assertEqual(m.entity_name({'id':57}),'57')
 def test_contact_is_not_lift(self):
  with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parents[2]/'log/grasp_stage3') as path:
   p=Path(path)
   pairs=[{'collision1':{'name':'workpiece::col'},'collision2':{'name':f'robot::{finger}::col'}} for finger in ['finger_left','finger_right']]
   (p/'contacts.json').write_text(json.dumps([{'wall':10,'data':{'contact':pairs}}]))
   (p/'poses_ground_truth.json').write_text(json.dumps([{'wall':1,'data':[{'name':'workpiece','position':{'z':1.2}}]},{'wall':11,'data':[{'name':'workpiece','position':{'z':.8}}]}]))
   r=m.analyze(p);self.assertEqual(r['both_fingers_contact_packets'],1);self.assertFalse(r['physical_lift_clear_of_support'])
if __name__=='__main__':unittest.main()
