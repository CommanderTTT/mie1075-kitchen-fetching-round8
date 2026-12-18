#!/usr/bin/env python3
"""Saved-frame diagnostic regression; old inspected test set is not unbiased."""
import json,pathlib,time,sys,numpy as np
from three_object_bottle_cap_association import associate_bottle_components
R=pathlib.Path(__file__).resolve().parents[1];D=R/'docs/verification/three_object_completion_20261028';rows=[]
records=[v for v in json.load(open(R/'datasets/kitchen_objects_v2/records.json')) if v['split']=='test']
for v in records:
 d=np.load(v['capture']);start=time.perf_counter();r=associate_bottle_components(d['rgb'],d['depth'],d['k'],d['transform']);rows.append({'name':v['name'],'source':v['capture'],'diagnostic_group':'old_inspected_test','true_bottle_count_evaluation_only':sum(x['class']=='mustard_bottle' for x in v['annotations']),'latency_ms':(time.perf_counter()-start)*1000,'association':r})
s=pathlib.Path(json.load(open(D/'F11_mustard_B_v7/saved_frame_candidate_replay.json'))['source_frame']).parent
for p in sorted(s.glob('*.npz'))[-8:]:
 d=np.load(p);start=time.perf_counter();r=associate_bottle_components(d['rgb'],d['depth'],d['k'],d['transform']);rows.append({'name':p.stem,'source':str(p),'diagnostic_group':'F11_same_failed_scene_not_independent','true_bottle_count_evaluation_only':1,'latency_ms':(time.perf_counter()-start)*1000,'association':r})
summary={}
for group in sorted({v['diagnostic_group'] for v in rows}):
 g=[v for v in rows if v['diagnostic_group']==group];summary[group]={}
 for n in sorted({v['true_bottle_count_evaluation_only'] for v in g}):
  selected=[v for v in g if v['true_bottle_count_evaluation_only']==n];summary[group][str(n)]={'n':len(selected),'raw_single_component':sum(v['association']['raw_component_count']==1 for v in selected),'prototype_single_instance':sum(v['association']['single_frame_instance_unambiguous'] for v in selected),'merged_fragments':sum(len(v['association']['associations']) for v in selected)}
# Negative invariants from the real fragment: remove depth or move observed
# fragment along camera ray well outside the corroborated cap: keep ambiguous.
v=json.load(open(D/'F11_mustard_B_v7/saved_frame_candidate_replay.json'));d=np.load(v['source_frame']);r=associate_bottle_components(d['rgb'],d['depth'],d['k'],d['transform']);assert r['raw_component_count']==2 and r['single_frame_instance_unambiguous'];from perception_stage2.core import color_candidates
fr=r['associations'][0]['fragment'];mask=color_candidates(d['rgb'],'mustard_bottle')[fr]['mask']>0
neg={}
for label,value in [('invalid_depth',np.nan),('inconsistent_depth',.25)]:
 depth=d['depth'].copy();depth[mask]=value;z=associate_bottle_components(d['rgb'],depth,d['k'],d['transform']);neg[label]={'association_count':len(z['associations']),'single_instance':z['single_frame_instance_unambiguous']};assert not z['single_frame_instance_unambiguous']
report={'summary':summary,'negative_invariants':neg,'rows':rows,'runtime_enabled':False,'evaluation_integrity':'Old test was already inspected; F11 frames share one arrangement. Diagnostic regression only; no new independent test or physical validation. No labels/weights/splits changed.'};(D/'F11_bottle_cap_association_offline.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps({'summary':summary,'negative_invariants':neg},indent=2))
