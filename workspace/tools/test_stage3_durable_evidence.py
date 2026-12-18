#!/usr/bin/env python3
"""Ensure a dying recorder preserves critical data and failed writes preserve old JSON."""
import json,os,unittest,uuid
from stage3_durable_evidence import ROOT,Journal,atomic_json
class DurableTest(unittest.TestCase):
 def setUp(self):
  self.folder=ROOT/'log/grasp_stage3/durable_unit'/uuid.uuid4().hex;self.folder.mkdir(parents=True)
 def test_ungraceful_exit_preserves_event(self):
  pid=os.fork()
  if pid==0:
   j=Journal(self.folder);j.append('feedback',{'phase':'release'},critical=True);os._exit(7)
  _,status=os.waitpid(pid,0);self.assertEqual(os.waitstatus_to_exitcode(status),7)
  self.assertEqual(json.loads((self.folder/'feedback.jsonl').read_text()),{'phase':'release'})
 def test_failed_serialization_keeps_checkpoint(self):
  target=self.folder/'progress.json';atomic_json(target,{'phase':'pickup'})
  with self.assertRaises(TypeError):atomic_json(target,{'bad':object()})
  self.assertEqual(json.loads(target.read_text()),{'phase':'pickup'})
if __name__=='__main__':unittest.main()
