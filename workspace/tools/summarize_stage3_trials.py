#!/usr/bin/env python3
"""Saved-evidence trial ledger. Never starts ROS, Gazebo, or robot commands."""
import json,argparse,hashlib,subprocess
from pathlib import Path
import numpy as np
from analyze_grasp_stage3 import analyze
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('--campaign',type=Path,default=ROOT/'log/grasp_stage3/intensive_20261023');a=p.parse_args();assert a.campaign.resolve().is_relative_to(ROOT)
rows=[]
control_paths=[x for x in subprocess.check_output(['git','diff','refs/checkpoints/before-stage3-intensive','--name-only','--','src'],cwd=ROOT,text=True).splitlines() if (ROOT/x).suffix!='.pgm']
current_hashes={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in control_paths}
def matches(snapshot):
 if not snapshot:return False
 for name,value in current_hashes.items():
  saved=snapshot.get('sha256',{}).get(name)
  if saved is None:
   try:saved=hashlib.sha256(subprocess.check_output(['git','show',snapshot['head']+':'+name],cwd=ROOT,stderr=subprocess.DEVNULL)).hexdigest()
   except (KeyError,subprocess.CalledProcessError):return False
  if saved!=value:return False
 return True
for number,run in enumerate(json.loads((a.campaign/'budget.json').read_text()),1):
 folder=Path(run['session'])
 if not (folder/'outcome.json').exists():
  rows.append({'trial':number,'session':str(folder),'startup_failed':True,'wall_seconds':run['wall_seconds'],'final_control_source_matches':False});continue
 result=analyze(folder);physical_file=a.campaign/f'trial{number:02d}_physical.json';physical=json.loads(physical_file.read_text()) if physical_file.exists() else {};setup=json.loads((folder/'manifest.json').read_text());truth=json.loads((folder/'poses_ground_truth.json').read_text());xy=[];last=-float('inf')
 for packet in truth:
  if packet['wall']-last<.5:continue
  base=next((x for x in packet['data'] if x['name']=='mobile_manipulator'),None)
  if base:xy.append([base['position']['x'],base['position']['y']]);last=packet['wall']
 distance=float(np.linalg.norm(np.diff(np.array(xy),axis=0),axis=1).sum()) if len(xy)>1 else 0.
 snapshot=json.loads((folder/'source_snapshot.json').read_text()) if (folder/'source_snapshot.json').exists() else {}
 row={'trial':number,'session':str(folder),'dx':setup['dx'],'dy':setup['dy'],'wall_seconds':run['wall_seconds'],'action_result':result['outcome'],'physical_navigation_distance_evaluation_m':distance,'physical_navigation_executed':distance>.2,'physical_grasp_lift_retreat_verified':result['physical_lift_and_retreat_verified'],'both_fingers_contact_packets':result['both_fingers_contact_packets'],'max_bottom_after_contact_m':result['max_bottom_z_after_finger_contact'],'release_executed':bool(physical.get('release_opening_observed_wall')),'post_retreat_stable_upright_verified':physical.get('post_retreat_stable_upright_verified',False),'release_clearance_acceptance_verified':physical.get('physical_placement_verified',False),'final_control_source_matches':result['test_mode']=='stage3_delivery.xml' and matches(snapshot),'physical_evidence':str(physical_file) if physical else None,'intervention':json.loads((folder/'intervention.json').read_text()) if (folder/'intervention.json').exists() else None};rows.append(row)
summary={'trials':rows,'counts':{key:sum(bool(r.get(key,False)) for r in rows) for key in ['physical_navigation_executed','physical_grasp_lift_retreat_verified','release_executed','post_retreat_stable_upright_verified','release_clearance_acceptance_verified']},'attempts':len(rows),'source_fingerprint_paths':control_paths,'final_strategy_attempts':sum(r['final_control_source_matches'] for r in rows),'final_strategy_verified':sum(r['final_control_source_matches'] and r.get('release_clearance_acceptance_verified',False) for r in rows),'truth_usage':'physical evaluation only; not supplied to runtime inference/control','note':'earlier final-upright success and strict contact-free-after-clearance acceptance are distinct; no reliability extrapolation'}
(a.campaign/'trial_ledger.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps({k:v for k,v in summary.items() if k!='trials'},indent=2))
