#!/usr/bin/env python3
"""Freeze balanced2 position x2 yaw x2 object x2 repeat matrix; setup only."""
import json,math,hashlib,random,datetime,itertools,subprocess
from pathlib import Path
import cv2,numpy as np,yaml
R=Path(__file__).resolve().parents[1];out=R/'config/stage4/expanded_20261026';assert not out.exists();out.mkdir();seed=10752699;rng=random.Random(seed);old=json.load(open(R/'config/stage4/baseline_rA_oA_rep1.json'));mapcfg=yaml.safe_load((R/'src/mobile_manipulator_gazebo/config/kitchen_stage1.yaml').read_text());mapfile=R/'src/mobile_manipulator_gazebo/config'/mapcfg['image'];image=cv2.imread(str(mapfile),0);origin=np.array(mapcfg['origin'][:2]);res=mapcfg['resolution'];configs=[]
for rep,pos,yaw,obj in itertools.product([1,2],['A','B'],['N','T'],['A','B']):
 cfg=json.loads(json.dumps(old));px,py={'A':(4.5,2.5),'B':(4.4,2.4)}[pos];angle=math.pi/2+(0 if yaw=='N' else .25);dx,dy={'A':(-.08,.03),'B':(-.04,-.02)}[obj];name=f'expanded_p{pos}_y{yaw}_o{obj}_r{rep}';cfg.update(id=name,robot_condition=pos,orientation_condition=yaw,object_condition=obj,robot_spawn=[px,py,.15,0,0,angle],dx=dx,dy=dy,settled_object_nominal=[4.5+dx,4+dy,.8],seed=seed,repetition=rep,cohort='original_physics_baseline_expanded_v1',headless=True,timeout_wall_seconds=900,seed_scope='matrix ordering only; Gazebo/ROS default scheduling not claimed deterministic')
 pts=np.array([[x,y] for x in np.linspace(-.505,.505,45) for y in np.linspace(-.36,.36,32)])@np.array([[math.cos(angle),math.sin(angle)],[-math.sin(angle),math.cos(angle)]])+[px,py];ij=np.floor((pts-origin)/res).astype(int);rr=image.shape[0]-1-ij[:,1];inside=(rr>=0)&(rr<image.shape[0])&(ij[:,0]>=0)&(ij[:,0]<image.shape[1]);assert inside.all() and (image[rr,ij[:,0]]>200).all(),name
 supportmargin=[.3-abs(dx)-.03,.25-abs(dy)-.03];assert min(supportmargin)>.05
 cfg['static_setup_validation'].update(map_footprint_pass=True,map_sha256=hashlib.sha256(mapfile.read_bytes()).hexdigest(),support_edge_margins_xy_m=supportmargin,orientation_independent_from_position=True)
 (out/(name+'.json')).write_text(json.dumps(cfg,indent=2)+'\n');configs.append(cfg)
# Blocked randomization: all8 cells in each repetition; no favorable-result selection.
order=[]
for rep in [1,2]:
 block=[c['id'] for c in configs if c['repetition']==rep];rng.shuffle(block);order.extend(block)
proof={'design':'2 positions x2 independent yaw levels x2 feasible objects x2 repetitions =16','initial_target':16,'authorized_maximum':24,'order_seed':seed,'order':order,'configs':configs,'reset':'fresh Gazebo/ROS/domain/partition/cache each trial; no in-process reset','method':'baseline','planner':'navfn_astar','headless':True,'no_experimental_modes':True,'historical_policy':'four previous formal missions preserved and separate. pA yawN matches historicalA; historicalB yaw+0.05 is not identical to newT+0.25; no naive pooled estimate','historical_sha256':{p:hashlib.sha256((R/p).read_bytes()).hexdigest() for p in ['docs/verification/stage4/trial_ledger.json','docs/verification/stage4/trial_metrics.csv']}}
(R/'docs/verification/stage4/expanded_20261026/protocol.json').write_text(json.dumps(proof,indent=2)+'\n');print('Validated',len(configs),'scenarios')
