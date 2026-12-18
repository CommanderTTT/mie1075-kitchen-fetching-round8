import json,math,xml.etree.ElementTree as E
from pathlib import Path
import numpy as np
from perception_stage2.kitchen_registry import OBJECTS
from perception_stage2.core import process,color_candidates,SPECS

def test_original_and_new_classes_are_distinct():
    assert SPECS['yellow_cylinder']['height']==.4 and SPECS['yellow_cylinder']['radius']==.03
    assert {'mustard_bottle','salt_jar'}<=set(SPECS)
    assert OBJECTS['mustard_bottle']['hsv']!=OBJECTS['salt_jar']['hsv']

def test_grasp_bands_and_clearance_are_physical():
    for s in OBJECTS.values():
        grip=s['height']/2+s['grasp_height_offset'];lo,hi=s['grasp_band_from_bottom']
        assert lo+.01<=grip<=hi-.01
        aperture=.01+2*s['closing_position']
        closing_span=s['width'] if s.get('shape')=='box' else 2*s['radius']
        assert math.isclose(closing_span-aperture,.003,abs_tol=1e-10)
        assert 2*s['radius']+.015<.13
        parts=sorted(s['parts'],key=lambda p:p['bottom']);assert parts[0]['bottom']==0
        for a,b in zip(parts,parts[1:]):assert abs(a['bottom']+a['height']-b['bottom'])<1e-9
        assert abs(parts[-1]['bottom']+parts[-1]['height']-s['height'])<1e-9

def test_absent_rejects_each_requested_class():
    rgb=np.zeros((80,100,3),np.uint8);depth=np.ones((80,100),np.float32);k=[100,0,50,0,100,40,0,0,1]
    for name in OBJECTS:
        result=process(rgb,depth,k,np.eye(4),name);assert not result['success'] and result['status']=='NO_DETECTION'

def test_new_assets_inertias_positive_and_origin_consistent():
    root=Path(__file__).resolve().parents[2]/'mobile_manipulator_gazebo/models/kitchen_objects'
    for name,s in OBJECTS.items():
        model=E.parse(root/(name+'.sdf')).find('model');i=model.find('link/inertial/inertia');assert all(float(i.findtext(k))>0 for k in ['ixx','iyy','izz'])
        assert len(model.findall('link/collision'))==len(s['parts'])
