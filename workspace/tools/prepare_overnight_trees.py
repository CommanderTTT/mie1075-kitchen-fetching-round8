#!/usr/bin/env python3
"""Add isolated candidate BTs; no baseline tree/named posture is modified."""
import argparse,json,xml.etree.ElementTree as E
from copy import deepcopy
from pathlib import Path
R=Path(__file__).resolve().parents[1];p=argparse.ArgumentParser();p.add_argument('--preplace-results',required=True,type=Path);a=p.parse_args();rows=json.load(open(a.preplace_results));names=[]
for height in [.12,.14]:
 row=next(x for x in rows if x['height']==height);assert row['ik_code']==row['lin_code']==1 and not row['invalid_states'];h=str(int(height*100));root=R/'src/pick_place_orchestrator/behavior_trees'
 for mode,source in [('full','stage3_alignment_full.xml'),('release','stage3_alignment_release.xml')]:
  t=E.parse(root/source)
  for node in t.iter():
   if node.get('grasp_height_offset') is not None:node.set('grasp_height_offset',str(height))
   if node.tag in ['PlanGrasp','AttachPayload']:node.set('strict_touch_links','true')
   if node.tag=='MoveArm' and node.get('phase')=='PICK_PHASE' and node.get('z_offset') is not None:node.set('z_offset',str(height+(.15 if node.get('step')=='LIFT' else 0)))
   if node.tag=='MoveArm' and node.get('named_pose')=='place_ready':node.attrib.pop('named_pose');node.set('joint_positions',';'.join(map(str,row['preplace_joints'])))
  dest=f'overnight_h{h}_{mode}.xml';E.indent(t);t.write(root/dest,encoding='unicode',xml_declaration=True);names.append(dest)
  if mode=='full':
   seq=t.find('.//Sequence');allchildren=list(seq)
   for kind,stop in [('pick','TARGET_ACQUISITION_PLACE'),('transport','PREPARE_PLACE')]:
    copy=deepcopy(t);s=copy.find('.//Sequence');idx=next(i for i,x in enumerate(s) if x.get('step')==stop)
    for node in list(s)[idx:]:s.remove(node)
    dest=f'overnight_h{h}_{kind}.xml';E.indent(copy);copy.write(root/dest,encoding='unicode',xml_declaration=True);names.append(dest)
 # Offline preflight contains no execution nodes.
 t=E.parse(root/'stage3_alignment_plan.xml')
 for node in t.iter():
  if node.tag=='PlanPlace':node.set('grasp_height_offset',str(height))
 dest=f'overnight_h{h}_place_plan.xml';t.write(root/dest,encoding='unicode',xml_declaration=True);names.append(dest)
launch=R/'src/pick_place_orchestrator/launch/stage3_orchestrator.launch.py';text=launch.read_text();anchor="choices=['stage3_alignment_plan.xml'";assert anchor in text
text=text.replace(anchor,"choices=["+','.join(repr(n) for n in names)+",'stage3_alignment_plan.xml'")
launch.write_text(text)
print(names)
