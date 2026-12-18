"""Select immutable finished-trial proof. Original raw data retained."""
import json,hashlib,shutil,xml.etree.ElementTree as E
from pathlib import Path
import cv2,numpy as np
R=Path(__file__).resolve().parents[1];out=R/'docs/verification/stage4/expanded_20261026';ledger=out/'trial_ledger_v2.json'
def preserve(src,dst):
 if not src.exists():return
 if dst.exists():assert dst.read_bytes()==src.read_bytes(),'Evidence overwrite'
 else:shutil.copy2(src,dst)
for row in json.load(open(ledger)):
 if row['classification']=='running':continue
 target=out/'trials'/row['trial_id'];target.mkdir(parents=True,exist_ok=True);folder=Path(row['folder']);session=Path(row['session'])
 for name in ['configuration.json','trial_result.json']:preserve(folder/name,target/name)
 proof=Path(row.get('analysis_result',folder/'result.json'))
 for name in ['result.json','result_physical.json','result_nonfinger_contacts.json','event_timeline.json']:preserve(proof.parent/name,target/name)
 for name in ['source_snapshot.json','result.json','shutdown_signals.json','evaluation_readiness.json','startup_readiness.json','mission_action_result.json','evaluation_start_scene.json','environment.json','journal_checkpoint.json']:preserve(session/name,target/('runtime_'+name))
 if not (target/'last_delivery.png').exists():
  for image in sorted((session/'delivery_images').glob('*.png'),reverse=True):
   if image.stat().st_size and cv2.imread(str(image)) is not None:preserve(image,target/'last_delivery.png');break
 outcome=json.load(open(session/'outcome.json'));end=outcome.get('finished_sim')
 if end is not None:
  observations=json.load(open(session/'perception.json'));recent=[v for v in observations if 0<=end-(v.get('observation_stamp',{}).get('sec',0)+v.get('observation_stamp',{}).get('nanosec',0)*1e-9)<=2.]
  context={'mission_outcome':outcome,'last2sim_seconds_perception_before_action_end':recent,'interpretation':'Source-time observations near action end, not proof of the exact callback read by orchestrator.'}
  (target/'action_end_context.json').write_text(json.dumps(context,indent=2)+'\n')
 # Copy original physics and resource hashes without huge raw sensor arrays.
 original=E.parse(R/'src/mobile_manipulator_gazebo/worlds/kitchen_stage1.sdf');actual=E.parse(folder/'fixture/world.sdf');op=original.find('world/physics');ap=actual.find('world/physics');physics_equal=(op is None and ap is None) or (op is not None and ap is not None and E.tostring(op)==E.tostring(ap));assert physics_equal
 summary={'runtime_source_commit':row['source_commit'],'runtime_sha256':hashlib.sha256((session/'source_snapshot.json').read_bytes()).hexdigest(),'world_physics_preserved':physics_equal,'renderer_lines':[]}
 for file in (session/'runtime_log_copies').rglob('ogre2.log'):
  summary['renderer_lines']=[l for l in file.read_text(errors='replace').splitlines() if 'GL_RENDERER' in l or 'Device Name:' in l]
 (target/'selected_proof.json').write_text(json.dumps(summary,indent=2)+'\n')
print('selected finished trials')
