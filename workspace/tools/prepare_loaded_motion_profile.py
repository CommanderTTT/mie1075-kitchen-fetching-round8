#!/usr/bin/env python3
"""Opt-in command profile inside an already unique trial fixture; no physics edits."""
import argparse,json,hashlib
from pathlib import Path
import yaml
R=Path(__file__).resolve().parents[1];p=argparse.ArgumentParser();p.add_argument('--fixture',type=Path,required=True);a=p.parse_args();f=a.fixture.resolve();assert f.is_relative_to(R/'log');m=json.load(open(f/'manifest.json'));assert 'loaded_navigation_profile' not in m
file=f/'nav2_params.yaml';old=file.read_bytes();config=yaml.safe_load(old);follow=config['controller_server']['ros__parameters']['FollowPath'];original={k:follow[k] for k in ['desired_linear_vel','rotate_to_heading_angular_vel','max_angular_accel']};follow.update(desired_linear_vel=.35,rotate_to_heading_angular_vel=.4,max_angular_accel=.4)
smoother=config['velocity_smoother']['ros__parameters'];before={k:smoother[k] for k in ['max_velocity','min_velocity','max_accel','max_decel']};smoother.update(max_velocity=[.35,0.,.5],min_velocity=[-.35,0.,-.5],max_accel=[.25,0.,.4],max_decel=[-.25,0.,-.4]);behavior=config['behavior_server']['ros__parameters'];behavior.update(max_rotational_vel=.4,min_rotational_vel=.1,rotational_accel=.4)
file.write_text(yaml.safe_dump(config,sort_keys=False));m.update(loaded_navigation_profile={'id':'loaded_soft_commands_v1','baseline_nav_sha256':hashlib.sha256(old).hexdigest(),'effective_nav_sha256':hashlib.sha256(file.read_bytes()).hexdigest(),'old_follower':original,'old_smoother':before,'changes':'lower commanded velocities/accelerations only; existing robot hardware limits, physics, footprint and collision constraints unchanged','pickup_clearance_backup_m':.15,'backup_speed_m_s':.05});(f/'manifest.json').write_text(json.dumps(m,indent=2)+'\n')
