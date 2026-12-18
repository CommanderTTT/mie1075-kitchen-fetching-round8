#!/usr/bin/env python3
"""Measured Stage3 campaign timing/resource ledger; no robot commands."""
from pathlib import Path
import json,re
import numpy as np
ROOT=Path(__file__).resolve().parents[1];base=ROOT/'log/grasp_stage3/intensive_20261023';rows=[]
for run in json.loads((base/'budget.json').read_text()):
 p=Path(run['session'])
 if not (p/'clock.json').exists() or not json.loads((p/'clock.json').read_text()):
  rows.append({'session':str(p),'wall_seconds_including_cleanup':run['wall_seconds'],'startup_failed':True});continue
 clocks=np.array(json.loads((p/'clock.json').read_text()));resources=json.loads((p/'resources.json').read_text());out=json.loads((p/'outcome.json').read_text());result=out.get('result') or {};renderer=(p/'runtime_log_copies/rendering/ogre2.log').read_text(errors='replace') if (p/'runtime_log_copies/rendering/ogre2.log').exists() else ''
 measured_resources=bool(resources)
 resource_rows=resources or [{'cpu_percent':float('nan'),'host_memory_percent':float('nan'),'available_bytes':0,'task_sum_rss_bytes':0}]
 row={'resource_samples_available':measured_resources,'session':str(p),'wall_seconds_including_cleanup':run['wall_seconds'],'simulated_seconds_observed':float(clocks[-1,1]-clocks[0,1]),'observed_clock_wall_seconds':float(clocks[-1,0]-clocks[0,0]),'average_observed_rtf':float((clocks[-1,1]-clocks[0,1])/(clocks[-1,0]-clocks[0,0])),'adapter_requested':run['adapter'],'gazebo_actual_gl_renderer':re.findall(r'GL_RENDERER = (.*)',renderer),'action_result':result,'interrupted':(p/'intervention.json').exists(),'cpu_percent_mean':float(np.mean([x['cpu_percent'] for x in resource_rows])),'cpu_percent_peak':max(x['cpu_percent'] for x in resource_rows),'host_memory_percent_peak':max(x['host_memory_percent'] for x in resource_rows),'minimum_available_ram_bytes':min(x['available_bytes'] for x in resource_rows),'peak_sum_task_rss_bytes':max(x['task_sum_rss_bytes'] for x in resource_rows),'nvidia_smi_observations':[x['nvidia_gpu'] for x in resources if 'nvidia_gpu' in x]};
 if not measured_resources:
  for key in ['cpu_percent_mean','cpu_percent_peak','host_memory_percent_peak','minimum_available_ram_bytes','peak_sum_task_rss_bytes']:row[key]=None
 feedback=json.loads((p/'feedback.json').read_text());clock=lambda w:float(clocks[np.argmin(abs(clocks[:,0]-w)),1]);navigation=[]
 for begin,end in [('REACH_PICKUP','PRECISION_PICKUP'),('NAVIGATE_TO_PLACE','PRECISION_DOCK')]:
  starts=[x['wall'] for x in feedback if x['msg'].get('current_step')==begin];ends=[x['wall'] for x in feedback if x['msg'].get('current_step')==end]
  if starts and ends:navigation.append({'from':begin,'until':end,'wall_seconds':ends[0]-starts[0],'sim_seconds':clock(ends[0])-clock(starts[0])})
 row['navigation_durations']=navigation
 row['placement_preflight_wall_seconds']=[float(x) for x in re.findall(r'COMPLETE placement checked:.*?planning_wall=([0-9.]+)',(p/'startup.log').read_text(errors='replace'))]
 row['laser_feedback_docking']=[{k:r[k] for k in ['success','message','goal','last_estimate','wall_seconds']} for f in sorted([*p.glob('precision_dock_*.json'),*p.glob('precision_pickup_*.json')]) for r in [json.loads(f.read_text())]]
 rows.append(row)
(base/'campaign_summary.json').write_text(json.dumps({'runs':rows,'cumulative_wall_seconds':sum(r['wall_seconds_including_cleanup'] for r in rows),'rss_note':'sum of process RSS can count shared pages more than once','rtf_note':'clock interval excludes initial startup; trials differ and are not a controlled GPU benchmark'},indent=2)+'\n')
for r in rows:
 if r.get('startup_failed'):print(Path(r['session']).name,'startup failed');continue
 print(Path(r['session']).name,'rtf',round(r['average_observed_rtf'],3),'wall',round(r['wall_seconds_including_cleanup'],1),'CPU',round(r['cpu_percent_mean'],1) if r['cpu_percent_mean'] is not None else None,'RAM%',r['host_memory_percent_peak'])
