#!/usr/bin/env python3
"""Pure geometry guards: dynamic object changes cannot enter static laser reference."""
import argparse,json,os,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from perception_stage2.laser_reference import static_visual_segments
p=argparse.ArgumentParser();p.add_argument('--world',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();base,provenance=static_visual_segments(a.world);root=ET.parse(a.world);changed=[]
for model in root.findall('.//world/model'):
 if model.get('name') in ['mustard_bottle','salt_jar','tea_box']:
  for name,text in [('pose','100 -100 50 1 2 3'),('static','true')]:
   e=model.find(name)
   if e is None:e=ET.SubElement(model,name)
   e.text=text
  changed.append(model.get('name'))
assert len(changed)==3
variant=a.output.with_suffix('.world.sdf');root.write(variant);other,othernames=static_visual_segments(variant);checks={'all3target_poses_changed_and_marked_static_for_negative_test':len(changed)==3,'reference_unchanged_by_target_changes':np.array_equal(base,other) and provenance==othernames,'no_target_name_in_reference':not any(any(c in x for c in changed) for x in provenance),'finite_nonzero_segments':bool(np.all(np.isfinite(base)) and np.all(np.linalg.norm(base[:,1]-base[:,0],axis=1)>0))};assert all(checks.values());a.output.write_text(json.dumps({'passed':True,'checks':checks,'segments':len(base),'source_world':str(a.world),'scope':'Offline negative/invariance test only; modified world NEVER launched'},indent=2)+'\n');print(a.output)
