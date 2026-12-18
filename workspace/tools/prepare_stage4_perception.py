#!/usr/bin/env python3
"""New held-out observation layouts, unchanged sensor, no motion commands."""
import json,subprocess,sys,math
from pathlib import Path
import xml.etree.ElementTree as E
ROOT=Path(__file__).resolve().parents[1];cfg=ROOT/'config/stage4';configs=[]
for group,spawn,yellow,blue,green in [(12,[4.10,2.60,.15],[4.46,4.00,.8],[4.70,3.91,.67],[4.28,4.12,.7]),(13,[3.96,2.62,.15],[4.52,4.05,.8],[4.29,3.89,.67],[4.72,4.10,.7])]:
 out=ROOT/f'log/stage4/perception_scene_{group}';subprocess.run([sys.executable,str(ROOT/'tools/prepare_perception_scene.py'),'--output',str(out),'--arrangement',str(group)],check=True)
 tree=E.parse(out/'world.sdf');w=tree.getroot().find('world');manifest=json.load(open(out/'manifest.json'));manifest.update(observation_spawn=spawn,original_yellow_spawn=[yellow[0],yellow[1],1.2],yellow_settled_center_expected=yellow,stage4_new_test_group=True)
 for name,pos in [('workpiece',yellow),('blue_box',blue),('green_cylinder',green)]:
  m=w.find(f"model[@name='{name}']");old=list(map(float,m.find('pose').text.split()));old[:3]=[pos[0],pos[1],1.2 if name=='workpiece' else pos[2]];m.find('pose').text=' '.join(map(str,old))
  for obj in manifest['objects']:
   if obj['name']==name:obj['position']=pos
 assert min(math.dist(p[:2],q[:2]) for i,p in enumerate([yellow,blue,green]) for q in [yellow,blue,green][i+1:])>.16
 tree.write(out/'world.sdf',encoding='unicode',xml_declaration=True);(out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n');configs.append({'group':group,'spawn':spawn,'yellow':yellow,'blue':blue,'green':green,'scene':str(out.relative_to(ROOT)),'scene_revision':2,'not_in_training_groups':[0,1,2,3],'distractor':'original wrong-size yellow puck retained','mode':'frozen observation robot, no controllers/motion; sensor unchanged'})
(cfg/'new_perception_layouts.json').write_text(json.dumps(configs,indent=2)+'\n')
