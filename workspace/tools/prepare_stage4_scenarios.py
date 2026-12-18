#!/usr/bin/env python3
"""Deterministic setup-only scenarios. No live robot or simulator calls."""
import json,math,hashlib
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
base=ROOT/'config/stage4';base.mkdir(exist_ok=True)
scene=json.loads((ROOT/'src/mobile_manipulator_gazebo/config/kitchen_scene.json').read_text());support=next(x for x in scene['boxes'] if x['id']=='pick_table__col')
rows=[]
for method in ['baseline','yolo11']:
 for robot,spawn in [('A',[4.5,2.5,.15,0,0,math.pi/2]),('B',[4.4,2.4,.15,0,0,math.pi/2+.05])]:
  for obj,delta in [('A',[-.08,.03]),('B',[-.04,-.02])]:
   row={'id':f'{method}_r{robot}_o{obj}_rep1','robot_condition':robot,'object_condition':obj,'robot_spawn':spawn,'dx':delta[0],'dy':delta[1],'settled_object_nominal':[4.5+delta[0],4+delta[1],.8], 'object_initial_spawn_z':1.2,'object_orientation_rpy':[0,0,0],'requested_class':'yellow_cylinder','method':method,'planner':'navfn_astar','seed':1075,'repetition':1,'timeout_wall_seconds':900,'headless':True,'baseline_ref':'stage3-physical-success-20261024','baseline_sha':'a88eeadd3da5d4eb90e6f47534a00f24317a4203','weights':'runs/perception_stage2/yolo11n/weights/best.pt' if method=='yolo11' else ''}
   # Read actual collision support; never infer its dimensions from visual cabinetry.
   x,y,z=row['settled_object_nominal'];assert abs(x-support['center'][0])+.03<support['size'][0]/2 and abs(y-support['center'][1])+.03<support['size'][1]/2
   assert 4.0<spawn[0]<4.9 and 2.0<spawn[1]<2.8
   row['static_setup_validation']={'support_footprint_pass':True,'support_height_m':support['center'][2]+support['size'][2]/2,'support_collision_size_m':support['size'],'support_edge_margins_xy_m':[support['size'][0]/2-abs(x-support['center'][0])-.03,support['size'][1]/2-abs(y-support['center'][1])-.03],'cylinder_radius_m':.03,'cylinder_height_m':.4,'robot_initial_clear_region':'validated pickup-approach aisle; exact map footprint checked by runner','notes':'z=1.2 initial drop matches successful fixture; settled pose evaluated independently. Seed describes configuration, not deterministic physics.'}
   (base/(row['id']+'.json')).write_text(json.dumps(row,indent=2)+'\n');rows.append(row)
(base/'matrix.json').write_text(json.dumps({'scenarios':rows,'design':'2 robot x 2 object x 2 detector; one repetition each; same Navfn A* and physics','limit':10},indent=2)+'\n')
print(len(rows),'scenarios')
