#!/usr/bin/env python3
"""Synthetic project-owned fixture only; does not use or invent a dataset model ID."""
from pathlib import Path
import importlib.util,json,hashlib,math,uuid,xml.etree.ElementTree as E
from types import SimpleNamespace
ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('prep',ROOT/'tools/partnet_assets.py');prep=importlib.util.module_from_spec(spec);spec.loader.exec_module(prep)
name='_synthetic_'+uuid.uuid4().hex;original=ROOT/'external/partnet/original'/name;original.mkdir(parents=True)
source=original/'fixture.urdf';source.write_text('''<robot name="synthetic_fixture"><link name="base"><inertial><mass value="1"/><inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial><visual><origin xyz="0 0 0.05"/><geometry><box size="1 1 0.1"/></geometry></visual></link><link name="panel"><visual><geometry><box size="1 .1 1"/></geometry></visual></link><joint name="hinge" type="revolute"><parent link="base"/><child link="panel"/><origin xyz=".5 0 .5"/><axis xyz="0 0 1"/><limit lower="-1.58" upper="1.58" effort="1" velocity="1"/></joint></robot>''')
poses=original/'closed.json';poses.write_text(json.dumps({'hinge':math.pi/2}));before=hashlib.sha256(source.read_bytes()).hexdigest()
args=SimpleNamespace(model_id=name,urdf=source,closed_poses=poses,scale=1.,bounds=[-.5,-.5,0,.55,.5,1],world_floor=[0,0,0]);prep.freeze(args)
assert hashlib.sha256(source.read_bytes()).hexdigest()==before
closed=E.parse(ROOT/'external/partnet/derived'/name/'closed.urdf').getroot();assert closed.find('joint').get('type')=='fixed';assert abs(float(closed.find('joint/origin').get('rpy').split()[2])-math.pi/2)<1e-8
sdf=E.parse(ROOT/'external/partnet/derived'/name/'model.sdf');assert len(sdf.findall('.//visual'))==2
poses.write_text('{}')
try:prep.freeze(args)
except AssertionError:pass
else:raise AssertionError('Must reject missing verified closed pose')
print('PASS: all-link conversion, nonzero closed transform, original immutability, missing-pose rejection; synthetic only')
