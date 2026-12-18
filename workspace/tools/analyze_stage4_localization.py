#!/usr/bin/env python3
"""Independent diagnosis of accepted map poses vs local RGB-D and localization."""
from pathlib import Path
import json,math,collections
import numpy as np
from stage3_evidence_time import align_packets
ROOT=Path(__file__).resolve().parents[1];base=ROOT/'docs/verification/stage4';rows=[]
for r in json.load(open(base/'trial_ledger.json')):
 s=Path(r['session']);c=np.array(json.load(open(s/'clock.json')));poses=align_packets(json.load(open(s/'poses_ground_truth.json')),c);tfs=json.load(open(s/'tf_snapshots.json'));targets=json.load(open(s/'accepted_targets.json'));record={'trial_id':r['trial_id'],'accepted_targets':[],'runtime_perception_status_counts':dict(collections.Counter(x['status'] for x in json.load(open(s/'perception.json'))))}
 for x in targets:
  st=x['header']['stamp'];t=st['sec']+st['nanosec']*1e-9;w=float(np.interp(t,c[:,1],c[:,0]));p=min(poses,key=lambda y:abs(y['wall']-w));obj=next(y for y in p['data'] if y['name']=='workpiece');robot=next(y for y in p['data'] if y['name']=='mobile_manipulator');tf=min(tfs,key=lambda y:abs(y['wall']-w));T=tf['transforms']['map<-base_footprint'];trans=T['transform'];stamp=T['header']['stamp'];record['accepted_targets'].append({'observation_sim':t,'target_error_map_xyz_mm':[(x['pose']['position'][k]-obj['position'][k])*1000 for k in 'xyz'],'base_translation_estimate_error_map_xyz_mm':[(trans['translation'][k]-robot['position'][k])*1000 for k in 'xyz'],'tf_snapshot_wall_delta_s':tf['wall']-w,'tf_source_sim_delta_s':stamp['sec']+stamp['nanosec']*1e-9-t,'truth_packet_wall_delta_s':p['wall']-w})
 rows.append(record)
(base/'localization_components.json').write_text(json.dumps({'trials':rows,'truth_input_to_control':False,'interpretation':'Accepted map-pose errors include robot localization. Nearest logged TF snapshot comparison shows similar XY bias; do not equate this to intrinsic RGB-D fitting error or claim exact causal decomposition. Live status counts span full missions including startup/out-of-view/held phases, not independent recognition requests.'},indent=2)+'\n')
