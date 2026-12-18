#!/usr/bin/env python3
"""Deterministic measured-input state-collector regressions; no ROS/Gazebo."""
import copy,json,sys,time
from pathlib import Path
R=Path(__file__).resolve().parents[2];sys.path.insert(0,str(R/'src/perception_stage2'))
from perception_stage2.joint_state_window import JointStateWindow,fixture_spec
S=fixture_spec(R/'src/mobile_manipulator_gazebo/config/gazebo_controllers.yaml',R/'src/mobile_manipulator_moveit_config/config/mobile_manipulator.srdf');N=S['arm']+S['fingers'];V=[S['expected'][n] for n in N];cases=[]
def put(w,n=N,v=None,t=99.95,recv=100.,source='actual_arm_source',vel=None,eff=()):
 return w.ingest(n,[S['expected'].get(k,0.) for k in n] if v is None else v,t,recv,10.+recv,1000.+recv,[0.]*len(n) if vel is None else vel,eff,source)
def check(name,fn,expected=True):
 result=fn();cases.append({'name':name,'actual':bool(result),'expected':expected,'passed':bool(result)==expected});assert cases[-1]['passed'],cases[-1]
def complete():w=JointStateWindow(S);put(w);return w
check('complete configuration-derived8joint measured state',lambda:complete().snapshot(100.)['ready'])
check('wheel-only cannot establish arm/hand',lambda:(lambda w:(put(w,['left_wheel_joint'],[0.]),w.snapshot(100.)['ready'])[1])(JointStateWindow(S)),False)
check('unrelated packet cannot erase fresh required state',lambda:(lambda w:(put(w,['left_wheel_joint'],[.4],t=100.),w.snapshot(100.)['ready'])[1])(complete()))
check('valid bounded partial updates',lambda:(lambda w:(put(w,N[:4],t=99.94),put(w,N[4:],t=99.98),w.snapshot(100.)['ready'])[2])(JointStateWindow(S)))
check('missing finger',lambda:(lambda w:(put(w,N[:-1]),w.snapshot(100.)['ready'])[1])(JointStateWindow(S)),False)
check('stale measured values',lambda:(lambda w:(put(w,t=99.49),w.snapshot(100.)['ready'])[1])(JointStateWindow(S)),False)
check('recent pre-start sample valid',lambda:(lambda w:(put(w,t=99.949,recv=99.95),w.snapshot(100.)['ready'])[1])(JointStateWindow(S)))
check('old updates cannot overwrite newer joint state',lambda:(lambda w:(put(w,v=[.4]*8,t=99.8),w.snapshot(100.)['ready'])[1])(complete()))
check('incoherent old partial collection rejected',lambda:(lambda w:(put(w,N[:4],t=99.7),put(w,N[4:],t=99.98),w.snapshot(100.)['ready'])[2])(JointStateWindow(S)),False)
check('duplicate conflicting names rejected',lambda:(lambda w:(put(w,N+[N[0]],V+[.2],t=100.),w.snapshot(100.)['ready'])[1])(complete()),False)
check('new complete data clears previous invalid epoch-local packet',lambda:(lambda w:(put(w,N+[N[0]],V+[.2],t=99.96),put(w,t=99.98),w.snapshot(100.)['ready'])[2])(complete()))
check('NaN position cannot use cached substitute',lambda:(lambda w:(put(w,v=[float('nan')]+V[1:],t=100.),w.snapshot(100.)['ready'])[1])(complete()),False)
check('wrong initial arm',lambda:(lambda w:(put(w,v=[.0101]+V[1:]),w.snapshot(100.)['ready'])[1])(JointStateWindow(S)),False)
check('wrong initial gripper',lambda:(lambda w:(put(w,v=V[:-1]+[.0011]),w.snapshot(100.)['ready'])[1])(JointStateWindow(S)),False)
check('same-source same-stamp conflict invalidates',lambda:(lambda w:(put(w,v=[.2]+V[1:]),w.snapshot(100.)['ready'])[1])(complete()),False)
check('conflicting overlapping publisher rejected',lambda:(lambda w:(put(w,v=[.2]+V[1:],t=99.96,source='incompatible_publisher'),w.snapshot(100.)['ready'])[1])(complete()),False)
check('clock reset invalidates even later-looking new values',lambda:(lambda w:(w.observe_clock(2.),put(w,t=2.,recv=2.),w.snapshot(2.)['ready'])[2])(complete()),False)
check('wrong future epoch rejected',lambda:(lambda w:(put(w,t=1e9),w.snapshot(100.)['ready'])[1])(JointStateWindow(S)),False)
check('missing optional effort remains unknown not zero',lambda:all(v['effort'] is None for v in complete().snapshot(100.)['joints'].values()))
check('missing velocity is explicit not synthesized',lambda:(lambda w:(put(w,vel=()),all(v['velocity'] is None for v in w.snapshot(100.)['joints'].values()))[1])(JointStateWindow(S)))
check('malformed name/value sizes rejected',lambda:(lambda w:(put(w,v=V[:-1]),w.snapshot(100.)['ready'])[1])(JointStateWindow(S)),False)
print(json.dumps({'passed':all(c['passed'] for c in cases),'cases':cases,'spec':S,'no_motion':True},indent=2))
