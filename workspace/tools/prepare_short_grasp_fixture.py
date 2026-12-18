#!/usr/bin/env python3
"""Explicit optional grasp/detector profile; original object physics unchanged."""
import argparse,json,subprocess,sys,hashlib,math,xml.etree.ElementTree as ET
from pathlib import Path
R=Path(__file__).resolve().parents[1];p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--class',dest='cls',choices=['salt_jar','mustard_bottle','tea_box'],required=True);p.add_argument('--style',choices=['side','top'],default='side');p.add_argument('--method',choices=['baseline','yolo11','staged_yolo_classical'],default='baseline');p.add_argument('--wrist1-turn',type=int,choices=[0,1],default=0);p.add_argument('--arrangement',choices=['A','B'],default='B');a=p.parse_args();out=a.output.resolve();assert out.is_relative_to(R) and not out.exists();subprocess.run([sys.executable,str(R/'tools/prepare_kitchen_objects.py'),'--output',str(out),'--target-class',a.cls,'--arrangement',a.arrangement,'--near-pickup','--active-observation'],check=True);m=json.load(open(out/'manifest.json'));m.update(grasp_style=a.style,method=a.method,profile_scope='controlled rigid closed object, actual RGB-D, optional grasp orientation; no changes to model physics')
if a.method!='baseline':
 freeze=json.load(open(R/'docs/verification/kitchen_objects_quintic_20261027/training_result.json'));w=Path(freeze['best_weights']);assert hashlib.sha256(w.read_bytes()).hexdigest()==freeze['best_sha256'];m.update(weights=str(w),weights_sha256=freeze['best_sha256'],python_prefix=str(R/'.venv-yolo/bin/python'))
if a.wrist1_turn:
 robot=ET.parse(out/'robot.urdf');joint='ur5e_wrist_1_joint';value=float(m['initial_arm'][joint])+2*math.pi;limit=robot.find("joint[@name='"+joint+"']/limit");assert float(limit.get('lower'))<=value<=float(limit.get('upper'))
 for j in robot.findall('ros2_control/joint'):
  if j.get('name')==joint:
   for interface in j.findall('command_interface')+j.findall('state_interface'):
    if interface.get('name')=='position':
     e=interface.find("param[@name='initial_value']")
     if e is None:e=ET.SubElement(interface,'param',name='initial_value')
     e.text=str(value)
 robot.write(out/'robot.urdf',encoding='unicode',xml_declaration=True);m['initial_arm'][joint]=value;m['initial_wrist1_expected']=value;m['wrist1_turns_before_grasp']=a.wrist1_turn;m['winding_scope']='initial empty-hand configuration only, same FK/camera geometry, original joint limits; no runtime pose reset'
(out/'manifest.json').write_text(json.dumps(m,indent=2)+'\n')
