#!/usr/bin/env python3
"""Generate only the kitchen SDF, collision manifest and map from local primitives.
The original demo is a read-only anchor/physics reference. Run from dev root.
"""
from pathlib import Path
import copy,json,math,xml.etree.ElementTree as E
ROOT=Path(__file__).resolve().parents[3]
assert Path.cwd().resolve()==ROOT
P=ROOT/'src/mobile_manipulator_gazebo'
base=E.parse(P/'worlds/nav_workspace.sdf');tree=copy.deepcopy(base);w=tree.getroot().find('world')
oldmeta=json.loads((P/'config/kitchen_scene.json').read_text())
# Observation housings are exactly the three 0.1 m boxes inherited from demo.
# Remove visuals only: sensor XML, link/pose, feeds and rate remain untouched.
for camera in ['overview_camera','pick_camera','place_camera']:
 m=next(m for m in w.findall('model') if m.get('name')==camera)
 for visual in list(m.findall('link/visual')):m.find('link').remove(visual)
removed=['divider_south','divider_middle','divider_north','pillar_a','pillar_b']
for m in list(w.findall('model')):
 if m.get('name') in removed:w.remove(m)
WHITE='.83 .82 .76 1';TOP='.18 .22 .24 1';METAL='.62 .69 .72 1';DARK='.035 .045 .05 1';WOOD='.57 .43 .29 1'
def txt(e,key,text):E.SubElement(e,key).text=str(text)
def pose(e,p):txt(e,'pose',' '.join(map(str,p)))
def material(v,color):
 m=E.SubElement(v,'material');txt(m,'ambient',color);txt(m,'diffuse',color)
def geom(parent,kind,size):
 g=E.SubElement(parent,'geometry');shape=E.SubElement(g,kind)
 if kind=='box':txt(shape,'size',' '.join(map(str,size)))
 else:txt(shape,'radius',size[0]);txt(shape,'length',size[1])
def model(name):
 m=E.SubElement(w,'model',name=name);txt(m,'static','true');return E.SubElement(m,'link',name='link')
def part(link,name,xyz,size,color=WHITE,collision=True,kind='box',rpy=(0,0,0)):
 if collision:
  c=E.SubElement(link,'collision',name=name);pose(c,(*xyz,*rpy));geom(c,kind,size)
 v=E.SubElement(link,'visual',name=name+'_visual');pose(v,(*xyz,*rpy));geom(v,kind,size);material(v,color)
 return v
# Low foreground perimeter avoids obscuring the kitchen; rear walls remain walls.
for m in w.findall('model'):
 name=m.get('name')
 if name.startswith('wall_'):
  if name=='wall_north':m.find('pose').text='1.3 4.6 1.25 0 0 0'
  if name=='wall_south':m.find('pose').text='1.3 -5.0 1.25 0 0 0'
  if name=='wall_west':m.find('pose').text='-5.4 -0.2 1.25 0 0 0'
  if name=='wall_east':m.find('pose').text='8.0 -0.2 1.25 0 0 0'
  for size in m.findall('.//box/size'):
   vals=list(map(float,size.text.split()))
   if name in ['wall_north','wall_south']:vals[0]=13.6
   else:vals[1]=9.8
   size.text=' '.join(map(str,vals))
  if name in ['wall_south','wall_west']:
   vals=list(map(float,m.findtext('pose').split()));vals[2]=.09;m.find('pose').text=' '.join(map(str,vals))
   for size in m.findall('.//box/size'):
    vals=list(map(float,size.text.split()));vals[2]=.18;size.text=' '.join(map(str,vals))
  for mat in m.findall('.//material'):
   mat.find('ambient').text='.79 .80 .78 1';mat.find('diffuse').text='.79 .80 .78 1'
# Reserve the previous conservative pickup arm envelope to y=4.7.
# A shallow exterior-wall alcove avoids moving the task or backing a tall wall into it.
north_wall=next(m for m in w.findall('model') if m.get('name')=='wall_north')
north_wall.find('pose').text='0 0 0 0 0 0'
for old in list(north_wall.findall('link')):north_wall.remove(old)
wall_link=E.SubElement(north_wall,'link',name='link')
for name,xyz,size in [('west_section',(-1.05,4.6,1.25),(8.9,.2,2.5)),('east_section',(6.85,4.6,1.25),(2.5,.2,2.5)),('pickup_rear',(4.5,5.,1.25),(2.6,.2,2.5)),('alcove_left',(3.3,4.7,1.25),(.2,.4,2.5)),('alcove_right',(5.7,4.7,1.25),(.2,.4,2.5))]:part(wall_link,name,xyz,size,'.79 .80 .78 1')
# Floor visual matches the reduced room; original ground collision/friction stay intact.
ground=next(m for m in w.findall('model') if m.get('name')=='ground_plane')
ground.find('link/visual/geometry/plane/size').text='13.2 9.4'
pose(ground.find('link/visual'),(1.3,-.2,0,0,0,0))
extra=E.SubElement(ground.find('link'),'visual',name='pickup_alcove_floor');pose(extra,(4.5,4.7,0,0,0,0));g=E.SubElement(extra,'geometry');plane=E.SubElement(g,'plane');txt(plane,'normal','0 0 1');txt(plane,'size','2.2 .4');material(extra,'.85 .85 .85 1')
# Dress existing pickup support without changing ANY collision or top height.
pick=next(m for m in w.findall('model') if m.get('name')=='pick_table')
for v in list(pick.findall('link/visual')):pick.find('link').remove(v)
l=pick.find('link')
part(l,'cabinet_finish',(0,0,-.015),(.6,.5,.57),WHITE,False)
part(l,'counter_finish',(0,0,.28),(.6,.5,.04),TOP,False)
for dx in [-.15,.15]:
 part(l,'door_'+str(dx),(dx,-.252,-.01),(.286,.014,.48),WHITE,False)
 part(l,'handle_'+str(dx),(dx,-.267,.13),(.10,.025,.022),METAL,False)
# Connected north leg: front edge y=3.75. Existing pick footprint is a precise cutout.
north=model('kitchen_north_counter')
# Body segments stop at z=.54. Sink cabinet stops at .38 below the recessed basin.
for name,x0,x1,z in [('west',1.,2.,.54),('sink_base',2.,3.,.38),('mid',3.,4.2,.54),('east',4.8,7.15,.54)]:
 part(north,name,((x0+x1)/2,4.125,(.05+z)/2),(x1-x0,.75,z-.05))
part(north,'behind_pick',(4.5,4.375,.295),(.6,.25,.49))
# Countertops with real sink hole: no top box fills basin or overlaps pick support.
for name,x0,x1,y0,y1 in [('west',1,2,3.75,4.5),('middle',3,4.2,3.75,4.5),('east',4.8,7.15,3.75,4.5),('pick_back',4.2,4.8,4.25,4.5),('sink_front',2,3,3.75,3.80),('sink_back',2,3,4.44,4.5)]:
 part(north,'top_'+name,((x0+x1)/2,(y0+y1)/2,.57),(x1-x0,y1-y0,.06),TOP)
# Door divisions, recessed kickboard, horizontal metal handles: visual detail only.
for i in range(10):
 x=1.16+i*.55
 if 4.18<x<4.82:continue
 part(north,'front_'+str(i),(x,3.742,.30),(.525,.016,.43),WHITE,False)
 part(north,'handle_'+str(i),(x,3.719,.46),(.18,.03,.022),METAL,False)
part(north,'kickboard',(4.075,3.78,.04),(6.15,.035,.08),DARK,False)
# Taller sink-cabinet fronts match the raised non-task section.
for elem in north:
 name=elem.get('name','')
 if name.startswith(('front_','handle_')) and float(elem.findtext('pose').split()[0])<3:
  vals=list(map(float,elem.findtext('pose').split()));vals[2]+=.14 if name.startswith('front_') else .25;elem.find('pose').text=' '.join(map(str,vals))
  if name.startswith('front_'):
   size=elem.find('geometry/box/size');dims=list(map(float,size.text.split()));dims[2]+=.28;size.text=' '.join(map(str,dims))
# East return joins the full depth of the north leg, no tall island obstacles.
# Raise only the sink/west block, safely >=1.5 m west of pickup center.
for elem in list(north):
 name=elem.get('name','')
 is_west=name.startswith(('west','sink_base','top_west','top_sink'))
 if is_west:
  vals=list(map(float,elem.findtext('pose').split()))
  if name.startswith(('west','sink_base')):
   size=elem.find('geometry/box/size');dims=list(map(float,size.text.split()));dims[2]+=.28;size.text=' '.join(map(str,dims));vals[2]+=.14
  else:vals[2]+=.28
  elem.find('pose').text=' '.join(map(str,vals))
east=model('kitchen_east_counter')
part(east,'base',(7.525,1.35,.435),(.75,6.3,.77)) # y -1.8 .. 4.9
part(east,'top',(7.525,1.35,.865),(.75,6.3,.07),TOP)
for i in range(11):
 y=-1.5+i*.58
 part(east,'door_'+str(i),(7.138,y,.44),(.016,.55,.70),WHITE,False)
 part(east,'handle_'+str(i),(7.115,y,.71),(.03,.18,.022),METAL,False)
part(east,'kickboard',(7.18,1.35,.04),(.035,6.3,.08),DARK,False)
# Sink is a recessed rectangular bowl, separate bottom and four walls/rim.
sink=model('kitchen_sink')
part(sink,'basin_bottom',(2.5,4.30,.405),(1.,.64,.035),METAL)
for name,xyz,size in [('left',(2.02,4.3,.50),(.04,.64,.20)),('right',(2.98,4.3,.50),(.04,.64,.20)),('front',(2.5,4.,.50),(.92,.04,.20)),('back',(2.5,4.6,.50),(.92,.04,.20))]:part(sink,name,xyz,size,METAL)
for name,xyz,size in [('rim_left',(2.015,4.3,.606),(.07,.70,.018)),('rim_right',(2.985,4.3,.606),(.07,.70,.018)),('rim_front',(2.5,3.985,.606),(.9,.07,.018)),('rim_back',(2.5,4.615,.606),(.9,.07,.018))]:part(sink,name,xyz,size,METAL)
# Small tap uses a conservative colliding envelope and cylinder visuals.
part(sink,'tap_envelope',(2.5,4.68,.77),(.10,.10,.34),METAL)
part(sink,'tap_spout_envelope',(2.5,4.56,.91),(.08,.30,.065),METAL)
part(sink,'tap_round_stem',(2.5,4.68,.77),(.045,.34),METAL,False,'cylinder')
part(sink,'tap_round_spout',(2.5,4.56,.91),(.034,.30),METAL,False,'cylinder',(math.pi/2,0,0))
for elem in list(sink):
 vals=list(map(float,elem.findtext('pose').split()));vals[1]-=.18;vals[2]+=.28
 if elem.get('name','').startswith('tap_'):vals[1]-=.08
 elem.find('pose').text=' '.join(map(str,vals))
# Four visible concentric burner discs and an oven on the west-facing front.
stove=model('kitchen_stove_oven')
part(stove,'hob',(7.525,1.4,.914),(.69,1.05,.028),DARK)
for i,(x,y) in enumerate([(7.34,1.14),(7.71,1.14),(7.34,1.66),(7.71,1.66)]):
 part(stove,'burner_'+str(i),(x,y,.938),(.16,.018),METAL,False,'cylinder')
 part(stove,'burner_inner_'+str(i),(x,y,.95),(.125,.012),DARK,False,'cylinder')
part(stove,'oven_surround',(7.121,1.4,.45),(.035,.98,.73),METAL,False)
part(stove,'oven_glass',(7.098,1.4,.38),(.018,.80,.43),DARK,False)
part(stove,'oven_handle',(7.06,1.4,.64),(.05,.70,.028),METAL,False)
for i in range(4):part(stove,'knob_'+str(i),(7.085,1.1+.2*i,.77),(.035,.035),DARK,False,'cylinder',(0,math.pi/2,0))
# Fridge terminates the return, distinct two-door face directed toward open room.
fridge=model('kitchen_refrigerator')
part(fridge,'body',(7.525,-2.25,.95),(.75,.85,1.90),WHITE)
part(fridge,'lower_door',(7.138,-2.25,.57),(.025,.81,.99),'.72 .76 .75 1',False)
part(fridge,'upper_door',(7.138,-2.25,1.49),(.025,.81,.78),'.72 .76 .75 1',False)
part(fridge,'door_seam',(7.118,-2.25,1.09),(.015,.82,.027),DARK,False)
for i,z in enumerate([.82,1.37]):part(fridge,'handle_'+str(i),(7.07,-1.95,z),(.065,.035,.36),METAL,False)
# Only two upper cabinets over sink/west end, clear of pickup arm volume.
upper=model('kitchen_upper_cabinets')
for i,x in enumerate([1.55,2.65]):
 part(upper,'box_'+str(i),(x,4.28,1.72),(1.03,.42,.65),WHITE)
 for j,dx in enumerate([-.25,.25]):
  part(upper,'door_'+str(i)+str(j),(x+dx,4.059,1.72),(.49,.022,.61),WHITE,False)
  part(upper,'handle_'+str(i)+str(j),(x+dx,4.032,1.55),(.12,.025,.022),METAL,False)
# Independent matching delivery worktop. Original red container remains EXACTLY intact.
delivery=model('kitchen_delivery_worktop')
for name,x0,x1,y0,y1 in [('left',3.45,4.2,-4.4,-3.75),('right',4.8,5.55,-4.4,-3.75),('back',4.2,4.8,-4.4,-4.25)]:
 part(delivery,'base_'+name,((x0+x1)/2,(y0+y1)/2,.16),(x1-x0,y1-y0,.32))
 part(delivery,'top_'+name,((x0+x1)/2,(y0+y1)/2,.35),(x1-x0,y1-y0,.06),TOP)
for i,x in enumerate([3.64,4.,5.,5.36]):
 part(delivery,'door_'+str(i),(x,-3.742,.16),(.32,.016,.27),WHITE,False)
 part(delivery,'handle_'+str(i),(x,-3.719,.25),(.12,.025,.02),METAL,False)
# Central dining table: actual top and four legs, never a hollow navigation route.
dining=model('kitchen_dining_table')
part(dining,'top',(0,0,.71),(2.0,1.0,.08),WOOD)
for i,x in enumerate([-.86,.86]):
 for j,y in enumerate([-.36,.36]):part(dining,'leg_'+str(i)+str(j),(x,y,.335),(.09,.09,.67),DARK)
# Four tucked, static chairs; footprint includes seat/back, all primitive collisions.
for i,(x,y) in enumerate([(-.60,-1.0),(.60,-1.0),(-.60,1.0),(.60,1.0)]):
 chair=model('kitchen_dining_chair_'+str(i));back_y=y+(-.23 if y<0 else .23)
 part(chair,'seat',(x,y,.43),(.46,.46,.06),WHITE)
 part(chair,'back',(x,back_y,.68),(.46,.045,.44),WOOD)
 for a,dx in enumerate([-.18,.18]):
  for b,dy in enumerate([-.18,.18]):part(chair,'leg_'+str(a)+str(b),(x+dx,y+dy,.20),(.045,.045,.40),DARK)
# Texture-free neutral floor, no added sensors/assets.
E.indent(tree,space='  ');tree.write(P/'worlds/kitchen_stage1.sdf',encoding='utf-8',xml_declaration=True)
# One source of truth: all static BOX collision shapes, plus plane's finite planning proxy.
def offset(e):
 p=list(map(float,e.findtext('pose','0 0 0 0 0 0').split()));assert p[3:]==[0,0,0];return p[:3]
boxes=[]
for m in w.findall('model'):
 if m.findtext('static')!='true':continue
 for l in m.findall('link'):
  for c in l.findall('collision'):
   size=c.findtext('geometry/box/size')
   if size:boxes.append({'id':m.get('name')+'__'+c.get('name'),'model':m.get('name'),'center':[sum(a) for a in zip(offset(m),offset(l),offset(c))],'size':list(map(float,size.split()))})
boxes.append({'id':'kitchen_floor','model':'ground_plane','center':[0,0,-.05],'size':[16,12,.1]})
features=oldmeta['features'];features.pop('wide_door_y',None);features.pop('narrow_passage_y',None)
scene={'frame':'map','planning_frame':'base_footprint','world_file':'kitchen_stage1.sdf','world_name':'simple_maze','revision':'kitchen_dining_v3','boxes':boxes,'features':features,'remove_collision_ids':[name+'__col' for name in removed]+['kitchen_counter_north__cabinet_col','kitchen_counter_south__cabinet_col','kitchen_pantry__cabinet_col','wall_north__col']}
(P/'config/kitchen_scene.json').write_text(json.dumps(scene,indent=2)+'\n')
width,height,res=320,240,.05;pixels=bytearray([254]*(width*height))
for b in boxes:
 if b['model']=='ground_plane':continue
 x,y,z=b['center'];sx,sy,sz=b['size']
 for row in range(max(0,math.floor((6-y-sy/2)/res)),min(239,math.ceil((6-y+sy/2)/res))+1):
  for col in range(max(0,math.floor((x-sx/2+8)/res)),min(319,math.ceil((x+sx/2+8)/res))+1):pixels[row*width+col]=0
for row in range(height):
 for col in range(width):
  x=-8+(col+.5)*res;y=6-(row+.5)*res
  if x < -5.3 or x > 7.9 or y < -4.9 or y > (4.9 if 3.4<=x<=5.6 else 4.5):pixels[row*width+col]=0
(P/'config/kitchen_stage1.pgm').write_bytes(b'P5\n320 240\n255\n'+pixels)
print('Generated coherent kitchen:',len(boxes),'collision boxes; no maze partitions/pillars')
