#!/usr/bin/env python3
import sys,copy,json,math
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).resolve().parent))
from transport_geometry import measure
I={'position':{'x':0.,'y':0.,'z':0.},'orientation':{'x':0.,'y':0.,'z':0.,'w':1.}}
attachment={'pose':copy.deepcopy(I),'primitives':[{'type':3,'dimensions':[.18,.029]}],'primitive_poses':[copy.deepcopy(I)]}
tf={'header':{'stamp':{'sec':10,'nanosec':0}},'transform':{'translation':{'x':0.,'y':0.,'z':0.},'rotation':{'x':0.,'y':0.,'z':0.,'w':1.}}}
def poses(angle=0,x=0.,gap=.05):
 q=Rotation.from_euler('y',angle,degrees=True).as_quat();obj=copy.deepcopy(I);obj['position']['x']=x;obj['orientation']=dict(zip(['x','y','z','w'],q.tolist()));return [{'source_sim':t,'poses':[dict(copy.deepcopy(I),name='mobile_manipulator'),dict(copy.deepcopy(obj),name='mustard_bottle')]} for t in [10-gap/2,10+gap/2]]
cases=[]
def check(name,ok):cases.append({'name':name,'passed':bool(ok)});assert ok,name
m=measure(poses(),tf,attachment);check('nominal full cylinder has10mm minimum pad',abs(m['analytic_containment_margin_m']-.01)<1e-9)
m=measure(poses(3),tf,attachment);check('small physical relative rotation remains bounded',m['analytic_containment_margin_m']>.0005 and abs(m['relative_axis_error_deg']-3)<1e-8)
check('29deg actual slip rejected',measure(poses(29),tf,attachment)['analytic_containment_margin_m']<0)
check('translation beyond positive pad rejected',measure(poses(x=.021),tf,attachment)['analytic_containment_margin_m']<0)
check('cap-up semantics not lost',measure(poses(180),tf,attachment)['relative_axis_error_deg']>179)
check('wide timestamp gap cannot be interpolated',measure(poses(gap=.081),tf,attachment) is None)
q=poses();q[0]['poses'][1]['orientation']['w']=-1;check('quaternion sign equivalence',abs(measure(q,tf,attachment)['relative_axis_error_deg'])<1e-8)
print(json.dumps({'passed':True,'cases':cases},indent=2))
