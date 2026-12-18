#!/usr/bin/env python3
"""Attach GUI-only to an existing owned trial; never starts a second server.
The trial runner adopts and cleans children with this exact ROS_LOG_DIR.
"""
import argparse,json,os,subprocess
from pathlib import Path
R=Path(__file__).resolve().parents[1];p=argparse.ArgumentParser();p.add_argument('--session',type=Path,required=True);p.add_argument('--view',choices=['overview','release'],default='overview');a=p.parse_args();s=a.session.resolve();assert s.is_relative_to(R/'log/grasp_stage3/runtime');env=os.environ.copy();env.update(json.load(open(s/'environment.json')));config=R/'src/mobile_manipulator_gazebo/config'/('kitchen_overhead_gui.config' if a.view=='overview' else 'stage3_release_closeup_gui.config');cmd=['gz','sim','-g','--gui-config',str(config)];out=s/'attached_gui.json';assert not out.exists();proc=subprocess.Popen(cmd,env=env,stdout=(s/'attached_gui.log').open('w'),stderr=subprocess.STDOUT,start_new_session=True);out.write_text(json.dumps({'pid':proc.pid,'command':cmd,'ROS_LOG_DIR':env['ROS_LOG_DIR'],'GZ_PARTITION':env['GZ_PARTITION'],'scope':'GUI only; already running server; runner cleanup ownership'},indent=2)+'\n');print(out)
