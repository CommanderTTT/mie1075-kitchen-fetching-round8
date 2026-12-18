#!/usr/bin/env python3
import sys,json,copy
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src/perception_stage2'))
from perception_stage2.payload_envelope import footprint_bounds
pose={'position':{'x':.35,'y':-.12,'z':1.},'orientation':{'x':0.,'y':0.,'z':0.,'w':1.}};part={'position':{},'orientation':{'w':1.}};shapes=[{'type':3,'dimensions':[.18,.029]}];cases=[]
for name,x,expected in [('current controlled carrying envelope',.35,True),('unmodeled overhang rejected',.50,False)]:
 p=copy.deepcopy(pose);p['position']['x']=x;v=footprint_bounds(p,shapes,[part]);assert v['inside_existing_footprint']==expected;cases.append(dict(name=name,passed=True,bounds=v))
print(json.dumps({'passed':True,'cases':cases},indent=2))
