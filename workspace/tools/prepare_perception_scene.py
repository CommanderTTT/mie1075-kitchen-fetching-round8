#!/usr/bin/env python3
"""Prepare independent scene and frozen real wrist-camera observation robot.
No runtime robot commands; does not alter the default world or robot description.
"""
import argparse,json,copy,subprocess,math
from pathlib import Path
import xml.etree.ElementTree as E
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--arrangement',type=int,default=0);a=p.parse_args();out=a.output.resolve();assert out.is_relative_to(ROOT);out.mkdir(parents=True,exist_ok=True)
world=E.parse(ROOT/'src/mobile_manipulator_gazebo/worlds/kitchen_stage1.sdf');w=world.getroot().find('world')
# Same room, original pickup/delivery objects and supports. New objects fit the
# original 0.6x0.5 pickup support, with non-overlapping geometry.
slots=[(4.30,3.94),(4.70,4.04)] if a.arrangement%2==0 else [(4.70,3.92),(4.30,4.06)]
delta=[-.025,0,.025][a.arrangement%3]
if a.arrangement>=8:slots=[(4.32,3.87),(4.68,4.10)] if a.arrangement%2==0 else [(4.68,3.86),(4.32,4.10)];delta=0
elif a.arrangement>=6:slots=[(4.30,4.10),(4.70,3.88)];delta=.01*(a.arrangement-6)
objects=[]
for i,(name,kind,dimensions,color) in enumerate([('blue_box','box',[.10,.10,.14],'0.05 0.15 0.9 1'),('green_cylinder','cylinder',[.035,.20],'0.05 0.8 0.1 1')]):
 x,y=slots[i];y+=delta;z=.6+dimensions[-1]/2;yaw=(.55+.1*(a.arrangement-8)) if a.arrangement>=8 else (a.arrangement%3)*.18
 m=E.SubElement(w,'model',name=name);E.SubElement(m,'static').text='true';E.SubElement(m,'pose').text=f'{x} {y} {z} 0 0 {yaw}';l=E.SubElement(m,'link',name='link')
 for tag in ['visual','collision']:
  v=E.SubElement(l,tag,name=tag);g=E.SubElement(E.SubElement(v,'geometry'),kind)
  if kind=='box':E.SubElement(g,'size').text=' '.join(map(str,dimensions))
  else:E.SubElement(g,'radius').text=str(dimensions[0]);E.SubElement(g,'length').text=str(dimensions[1])
  if tag=='visual':
   mat=E.SubElement(v,'material');E.SubElement(mat,'ambient').text=color;E.SubElement(mat,'diffuse').text=color
 objects.append({'name':name,'class':name,'position':[x,y,z],'yaw':yaw,'dimensions':dimensions,'static':True})
# Same-colour wrong-sized distractor: yellow flat puck on unused left corner.
m=E.SubElement(w,'model',name='yellow_distractor');E.SubElement(m,'static').text='true';E.SubElement(m,'pose').text='4.29 4.18 .61 0 0 0';l=E.SubElement(m,'link',name='link')
for tag in ['visual','collision']:
 v=E.SubElement(l,tag,name=tag);c=E.SubElement(E.SubElement(v,'geometry'),'cylinder');E.SubElement(c,'radius').text='.025';E.SubElement(c,'length').text='.02'
 if tag=='visual':
  mat=E.SubElement(v,'material');E.SubElement(mat,'ambient').text='1 1 0 1';E.SubElement(mat,'diffuse').text='1 1 0 1'
light=w.find('light')
if light is not None:
 light.find('diffuse').text=' '.join([str([.7,.85,1.0][a.arrangement%3])]*3+['1'])
world.write(out/'world.sdf',encoding='unicode',xml_declaration=True)
urdf=E.fromstring(subprocess.check_output(['xacro',str(ROOT/'src/mobile_manipulator_description/urdf/mobile_manipulator.gazebo.xacro')]))
q={'ur5e_shoulder_lift_joint':-1.5708,'ur5e_elbow_joint':1.5708}
for j in urdf.findall('joint'):
 if j.get('type')=='fixed':continue
 value=q.get(j.get('name'),0);origin=j.find('origin')
 if origin is None:origin=E.SubElement(j,'origin',xyz='0 0 0',rpy='0 0 0')
 matrix=Rotation.from_euler('xyz',list(map(float,origin.get('rpy','0 0 0').split()))).as_matrix();axis=j.find('axis');axis=np.array(list(map(float,axis.get('xyz','1 0 0').split()))) if axis is not None else np.array([1.,0,0])
 if j.get('type') in ['revolute','continuous']:origin.set('rpy',' '.join(map(str,Rotation.from_matrix(matrix@Rotation.from_rotvec(axis*value).as_matrix()).as_euler('xyz'))))
 elif j.get('type')=='prismatic':origin.set('xyz',' '.join(map(str,np.array(list(map(float,origin.get('xyz','0 0 0').split())))+matrix@axis*value)))
 j.set('type','fixed')
 for child in list(j):
  if child.tag not in ['origin','parent','child']:j.remove(child)
for control in urdf.findall('ros2_control'):urdf.remove(control)
for gz in urdf.findall('gazebo'):
 for plugin in gz.findall('plugin'):gz.remove(plugin)
E.SubElement(E.SubElement(urdf,'gazebo'),'static').text='true'
E.ElementTree(urdf).write(out/'robot.urdf',encoding='unicode',xml_declaration=True)
spawn=[4.01+[-.08,0,.08][a.arrangement%3],2.50,0.15]
if a.arrangement>=8:spawn=[4.13 if a.arrangement%2==0 else 3.89,2.68,0.15]
elif a.arrangement>=6:spawn=[4.01,2.30+.04*(a.arrangement-6),.15]
manifest={'scene_revision':2,'arrangement':a.arrangement,'split':('train' if a.arrangement<6 else 'val' if a.arrangement<8 else 'test'),'observation_spawn':spawn,'joint_values':q,'objects':objects,'original_yellow_spawn':[4.5,4,1.2],'yellow_settled_center_expected':[4.5,4,.8],'ground_truth_policy':'static placements for blue/green; query actual Gazebo yellow pose for evaluation; never inference','sensor':'unchanged real wrist rgbd macro; all joints frozen at stowed initialization; no controllers'}
(out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n');print(out)
