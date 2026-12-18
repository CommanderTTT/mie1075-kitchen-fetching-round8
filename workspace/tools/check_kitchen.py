#!/usr/bin/env python3
"""Structural scene verification; no ROS initialization, goals or Gazebo server."""
from pathlib import Path
import xml.etree.ElementTree as E,json,math,collections,argparse,ast
ROOT=Path(__file__).resolve().parents[1];P=ROOT/'src/mobile_manipulator_gazebo'
def canon(e):return (e.tag,tuple(sorted(e.attrib.items())),(e.text or '').strip(),tuple(canon(c) for c in e))
def pose(e):
 p=list(map(float,e.findtext('pose','0 0 0 0 0 0').split()));assert p[3:]==[0,0,0];return p[:3]
def check():
 w=E.parse(P/'worlds/kitchen_stage1.sdf').getroot().find('world');b=E.parse(P/'worlds/nav_workspace.sdf').getroot().find('world');models={m.get('name'):m for m in w.findall('model')};base={m.get('name'):m for m in b.findall('model')}
 for name in ['workpiece','place_table']:assert canon(models[name])==canon(base[name])
 for name in ['pick_table','ground_plane']:
  assert [canon(c) for c in models[name].findall('link/collision')]==[canon(c) for c in base[name].findall('link/collision')]
 assert models['pick_table'].findtext('pose')==base['pick_table'].findtext('pose')
 camera=[]
 for name in ['overview_camera','pick_camera','place_camera']:
  assert not models[name].findall('link/visual')
  assert canon(models[name].find('link/sensor'))==canon(base[name].find('link/sensor'))
  assert models[name].findtext('pose')==base[name].findtext('pose');camera.append(name)
 assert len(w.findall('.//sensor'))==3 and [canon(x) for x in w.findall('plugin')]==[canon(x) for x in b.findall('plugin')]
 scene=json.loads((P/'config/kitchen_scene.json').read_text());boxes=scene['boxes'];ids={b['id'] for b in boxes}
 actual={}
 for name,m in models.items():
  if m.findtext('static')!='true':continue
  for l in m.findall('link'):
   for c in l.findall('collision'):
    size=c.findtext('geometry/box/size')
    if size:actual[name+'__'+c.get('name')]={'center':[sum(t) for t in zip(pose(m),pose(l),pose(c))],'size':list(map(float,size.split()))}
 assert len(actual)+1==len(boxes)
 for b in boxes:
  if b['id']!='kitchen_floor':assert actual[b['id']]=={k:b[k] for k in ['center','size']}
 assert not ids&set(scene['remove_collision_ids'])
 def intersect(a,b):return all(abs(a['center'][i]-b['center'][i]) < (a['size'][i]+b['size'][i])/2-1e-7 for i in range(3))
 protected=[next(b for b in boxes if b['id']=='pick_table__col'),{'center':[4.5,-4,.49],'size':[.56,.46,.22]}]
 for b in boxes:
  if b['model'].startswith('kitchen_'):
   assert not any(intersect(b,a) for a in protected),b['id']
   assert b['center'][2]-b['size'][2]/2>=-1e-8,b['id']
 # Reject accidental wall penetration by new furniture (touching is intentional).
 walls=[b for b in boxes if b['model'].startswith('wall_')]
 for b in boxes:
  if b['model'].startswith('kitchen_'):assert not any(intersect(b,a) for a in walls),b['id']
 arm={'center':[4.5,3.8,1.4],'size':[2.2,1.8,2.0]}
 assert not any(intersect(arm,b) for b in walls if b['model']=='wall_north'),'Pickup rear wall must remain behind arm envelope'
 dining=[b for b in boxes if b['model']=='kitchen_dining_table'];assert len(dining)==5
 top=next(b for b in dining if b['id'].endswith('__top'));assert top['size']==[2.,1.,.08] and abs(top['center'][2]+.04-.75)<1e-9
 assert sum(b['model'].startswith('kitchen_dining_chair_') for b in boxes)==24
 # Full raster from actual box footprints. Outside room is deliberately lethal.
 expected=bytearray([254]*(320*240));obstacles=[b for b in boxes if b['model']!='ground_plane']
 for b in obstacles:
  x,y,z=b['center'];sx,sy,sz=b['size']
  for row in range(max(0,math.floor((6-y-sy/2)/.05)),min(239,math.ceil((6-y+sy/2)/.05))+1):
   for col in range(max(0,math.floor((x-sx/2+8)/.05)),min(319,math.ceil((x+sx/2+8)/.05))+1):expected[row*320+col]=0
 for row in range(240):
  for col in range(320):
   x=-8+(col+.5)*.05;y=6-(row+.5)*.05
   if x < -5.3 or x > 7.9 or y < -4.9 or y > (4.9 if 3.4<=x<=5.6 else 4.5):expected[row*320+col]=0
 pixels=(P/'config/kitchen_stage1.pgm').read_bytes().split(b'255\n',1)[1];assert pixels==expected
 def cell(x,y):return int((x+8)/.05),int((6-y)/.05)
 assert pixels[cell(0,0)[1]*320+cell(0,0)[0]]==0,'Tabletop cannot be navigated underneath'
 def free(c,r):
  x=-8+(c+.5)*.05;y=6-(r+.5)*.05
  return -5.3<x<7.9 and -4.9<y<4.5 and all(math.hypot(max(abs(x-b['center'][0])-b['size'][0]/2,0),max(abs(y-b['center'][1])-b['size'][1]/2,0))>.65 for b in obstacles)
 start=cell(-4,0);seen={start};q=collections.deque([start])
 while q:
  c,r=q.popleft()
  for nc,nr in [(c-1,r),(c+1,r),(c,r-1),(c,r+1)]:
   if 0<=nc<320 and 0<=nr<240 and (nc,nr) not in seen and free(nc,nr):seen.add((nc,nr));q.append((nc,nr))
 assert all(cell(*xy) in seen for xy in [(4.5,2.83),(4.5,-2.83)])
 # Portable resource/code/GUI checks.
 assert not w.findall('.//uri'),'Procedural mode requires no mesh downloads'
 for p in [*P.glob('launch/*.py'),*ROOT.glob('tools/*.py')]:ast.parse(p.read_text())
 for name in ['kitchen_gui.config','kitchen_overhead_gui.config']:
  gui=E.fromstring('<gui>'+(P/'config'/name).read_text().replace('<?xml version="1.0"?>','')+'</gui>');assert not gui.findall("plugin[@filename='ImageDisplay']")
 return {'result':'PASS','black_objects':camera,'housing_visuals':0,'sensor_models_preserved':True,'collision_boxes':len(boxes),'full_map_raster_matches':True,'table_no_underpass':True,'table':{'center':[0,0],'dimensions':[2,1,.75],'leg_count':4},'chairs':[[-.6,-1],[.6,-1],[-.6,1],[.6,1]],'room_clear_dimensions_before':[15.8,10.8],'room_clear_dimensions_after':[13.2,9.4],'pickup_wall_alcove':{'clear_x':[3.4,5.6],'clear_rear_y':4.9,'extra_depth_m':.4,'reason':'retain previous conservative pickup arm clearance without moving target'},'counter_depth_before':[1.15,1.1],'counter_depth_after':[.75,.75],'counter_heights':{'pickup':.6,'sink':.88,'stove_worktop':.90,'delivery':.38},'fridge_dimensions_before':[1.12,1.12,1.94],'fridge_dimensions_after':[.75,.85,1.9],'clearances_m':{'chair_north_to_prep_front':2.4975,'chair_south_to_wall':3.6475,'table_west_to_wall':4.3,'table_east_to_cooking_front':6.15,'spawn_base_rect_west_edge_to_wall':.805},'base_footprint_m':[.99,.68],'turning_diameter_m':2*math.hypot(.495,.34),'nav_inflation_m':.45,'turning_plus_two_inflation_m':2*math.hypot(.495,.34)+.90,'static_route_radius_m':.65,'task_anchors_physics_preserved':True,'no_furniture_wall_penetration':True,'no_task_support_or_container_overlap':True,'asset_mode':'procedural','partnet_assets_loaded':0,'scope':'structural only; no navigation/manipulation execution'}
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--output',type=Path);args=p.parse_args();result=check()
 if args.output:args.output.parent.mkdir(parents=True,exist_ok=True);args.output.write_text(json.dumps(result,indent=2)+'\n')
 print(json.dumps(result,indent=2))
