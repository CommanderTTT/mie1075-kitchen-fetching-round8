#!/usr/bin/env python3
"""Read-only duplicate-simulation guard. Never terminates any process."""
import json,psutil,sys
active=[]
for p in psutil.process_iter(['pid','name','status','cmdline']):
 try:
  if p.info['status']=='zombie':continue
  command=' '.join(p.info['cmdline'] or [])
  if p.info['name'] in ['gz','move_group','orchestrator_node','parameter_bridge'] or command.startswith('gz sim ') or (p.info['name']=='ruby' and '/gz sim' in command):active.append({'pid':p.pid,'name':p.info['name']})
 except(psutil.NoSuchProcess,psutil.AccessDenied):pass
print(json.dumps({'simulation_idle':not active,'active':active,'policy':'read only; no process termination'},indent=2));sys.exit(bool(active))
