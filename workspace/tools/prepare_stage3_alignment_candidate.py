#!/usr/bin/env python3
"""Generate isolated candidate trees; default successful trees remain unchanged."""
import argparse,json,xml.etree.ElementTree as E
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('--height',type=float,default=.1);p.add_argument('--depth',type=float,default=.055);p.add_argument('--closing',type=float,default=.0235);a=p.parse_args();assert .06<=a.height<=.12 and .025<=a.depth<=.055 and .02<=a.closing<=.025
for source,dest in [('stage3_pick_upper.xml','stage3_alignment_pick.xml'),('stage3_delivery.xml','stage3_alignment_full.xml'),('stage3_release.xml','stage3_alignment_release.xml')]:
 tree=E.parse(ROOT/'src/pick_place_orchestrator/behavior_trees'/source)
 for node in tree.iter():
  if node.get('grasp_height_offset') is not None:node.set('grasp_height_offset',str(a.height))
  if node.tag=='PlanPlace':node.set('transfer_padding','0.020')
  if node.get('grasp_depth') is not None:node.set('grasp_depth',str(a.depth))
  if node.tag=='MoveArm' and node.get('phase')=='PICK_PHASE' and node.get('z_offset') is not None:node.set('z_offset',str(a.height+(.15 if node.get('step')=='LIFT' else 0)))
  if node.tag=='MoveArm' and node.get('x_offset')=='0.035':node.set('x_offset',str(a.depth))
  if node.tag=='GripperControl' and node.get('command')=='close':node.set('closing_position',str(a.closing))
  if node.tag=='Sequence':
   for child in list(node):
    if child.tag=='RequireFingerContacts' and (list(node).index(child)>0) and list(node)[list(node).index(child)-1].tag=='GripperControl':node.insert(list(node).index(child)+1,E.Element('GripAlignment'))
 for seq in tree.iter('Sequence'):
  for child in list(seq):
   if child.tag=='AttachPayload':
    i=list(seq).index(child)
    if i==0 or list(seq)[i-1].tag!='GripAlignment':seq.insert(i,E.Element('GripAlignment',phase=child.get('phase','PICK_PHASE'),step='VALIDATE_HELD_MODEL',step_index=child.get('step_index','5')))
 if source=='stage3_release.xml':
  seq=tree.find('.//Sequence');anchor=next(i for i,n in enumerate(seq) if n.tag=='GripperControl' and n.get('command')=='close');steps=[E.Element('ToolOffset',pose='{observation_pose}'),E.Element('MoveArm',target_pose='{observation_pose}',planner_id='LIN',phase='PLACE_PHASE',step='OBSERVE_TARGET',step_index='10'),E.Element('PerceptionAcquire',target_class='yellow_cylinder',output_frame='map',target_pose='{observed_target}'),E.Element('MoveArm',target_pose='{observed_target}',x_offset=str(a.depth),z_offset=str(a.height),planner_id='LIN',velocity_scaling='.1',acceleration_scaling='.1',phase='PICK_PHASE',step='GRASP',step_index='4')]
  for i,n in enumerate(steps):seq.insert(anchor+i,n)
  attach=next(i for i,n in enumerate(seq) if n.tag=='AttachPayload');lift=[E.Element('ToolOffset',backoff='0',up='.10',pose='{lifted_pose}'),E.Element('MoveArm',target_pose='{lifted_pose}',planner_id='LIN',velocity_scaling='.1',acceleration_scaling='.1',phase='PLACE_PHASE',step='LIFT',step_index='10'),E.Element('RequireFingerContacts')]
  for i,n in enumerate(lift):seq.insert(attach+1+i,n)
 E.indent(tree);tree.write(ROOT/'src/pick_place_orchestrator/behavior_trees'/dest,encoding='unicode',xml_declaration=True)
print(json.dumps(vars(a)))
