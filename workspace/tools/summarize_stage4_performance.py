#!/usr/bin/env python3
"""Saved-data performance summary; no runtime or control calls."""
from pathlib import Path
import json,csv,collections,hashlib,math
import numpy as np
ROOT=Path(__file__).resolve().parents[1];base=ROOT/'log/stage4/performance';out=ROOT/'docs/verification/stage4/performance';out.mkdir(exist_ok=True)
inputs=[base/'original_session.json']+sorted(base.glob('20*/session.json'));rows=[]
for pointer in inputs:
 s=Path(json.load(open(pointer))['session']);p=s/'performance_profile.json'
 if not p.exists():continue
 d=json.load(open(p));cfg=json.load(open(s/'manifest.json'))['performance'];clock=np.array(d['clock']);cut=d['resources'][0]['wall']+d['warmup_wall'];c=clock[clock[:,0]>=cut];grid=np.arange(c[0,0],c[-1,0],1.);bins=np.diff(np.interp(grid,c[:,0],c[:,1]));physics=[]
 for line in (s/'physics_profile.jsonl').read_text().splitlines():
  try:x=json.loads(line)
  except ValueError:continue
  if c[0,1]<=x['sim']<=c[-1,1]:physics.append(x)
 resources=[x for x in d['resources'] if x['wall']>=cut];cpu=collections.defaultdict(list)
 for x in resources:
  for v in x['processes']:
   if v['cpu_core_percent'] is not None:cpu[v['pid']].append(v['cpu_core_percent'])
 top=[{'pid':pid,'mean_cpu_core_percent':float(np.mean(v)),'command':d['process_labels'][str(pid)]['command']} for pid,v in sorted(cpu.items(),key=lambda x:-np.mean(x[1]))[:12]]
 rates=d.get('native_sensor_measurement',{}).get('rates',d['rates']);native=bool(d.get('native_sensor_measurement'));cleanup=json.load(open(s/'result.json'));shut=json.load(open(s/'shutdown_signals.json'));ev=[json.loads(x) for x in (s/'process_events.jsonl').read_text().splitlines() if x.strip()];first=min(x['wall'] for x in ev if x['kind']=='start');signals=[x['wall'] for x in shut['signals'] if x['role']=='launch_once'];last=max([x['wall'] for x in ev]+[x['wall'] for x in shut['signals']]);raw=json.load(open(s/'resources.json'));gpu=[x['nvidia_gpu'] for x in raw if x.get('nvidia_gpu') and x['wall']>=cut];env=json.load(open(s/'environment.json'));run_cfg=json.load(open(pointer.parent/'config.json')) if (pointer.parent/'config.json').exists() else {}
 row={'run':pointer.parent.name if pointer.name!='original_session.json' else 'original_initial','session':str(s.relative_to(ROOT)),'profile':cfg['profile'],'candidate_revision':cfg.get('candidate_revision','initial'),'target_rtf':cfg['requested_rtf'],'dds_transport':env.get('FASTDDS_BUILTIN_TRANSPORTS',run_cfg.get('dds_transport','UDPv4')),'average_rtf':d['average_rtf'],'median_1s_rtf':float(np.median(bins)),'median_gz_reported_rtf':d['median_rtf'],'steady_wall_seconds':float(c[-1,0]-c[0,0]),'wall_for_30_sim_seconds':float(np.interp(c[0,1]+30,c[:,1],c[:,0])-c[0,0]) if c[-1,1]-c[0,1]>=30 else None,'total_wall_seconds':cleanup['wall_seconds_including_cleanup'],'physics_update_wall_us':float(np.mean([x['mean_update_wall_us'] for x in physics])) if physics else None,'physics_update_thread_cpu_us':float(np.mean([x['mean_update_thread_cpu_us'] for x in physics])) if physics else None,'all_observed_step_sizes':sorted({x['msg'].get('step_size',{}).get('nsec',0) for x in d['stats']}),'startup_to_clock_s':float(clock[0,0]-first),'shutdown_s':last-signals[0] if signals else None,'peak_task_sum_rss_bytes':max(sum(p['rss'] for p in x['processes']) for x in resources),'peak_wsl_memory_percent':max(x['host_memory_percent'] for x in resources),'sensor_rate_measurement':'native_cpp' if native else 'python_receive_counts_not_sensor_generation_rate','sensor_rates':rates,'gpu_samples':gpu,'mean_host_cpu_percent':float(np.mean([x['cpu_percent'] for x in raw if x['wall']>=cut])),'top_threads_sample':resources[-2]['top_threads'],'top_process_cpu':top,'all_process_cpu':[{'pid':pid,'mean_cpu_core_percent':float(np.mean(v)),'command':d['process_labels'][str(pid)]['command']} for pid,v in sorted(cpu.items(),key=lambda x:-np.mean(x[1]))],'last_graph':d['graphs'][-1],'no_motion':True,'cleanup_violations':cleanup['permission_scope_violations'],'remaining_owned':cleanup['remaining_owned_processes']}
 rows.append(row)
(out/'benchmarks.json').write_text(json.dumps({'runs':rows,'scope':'fresh server per no-motion benchmark;30wallsecond warmup, approximately55seconds steady sample. Initial Python image counts underestimate actual source/bridge rates; prefer later native counters. Never infer physical equivalence from these runs.'},indent=2)+'\n')
fields=['run','profile','candidate_revision','target_rtf','dds_transport','average_rtf','median_1s_rtf','total_wall_seconds','wall_for_30_sim_seconds','mean_host_cpu_percent','physics_update_wall_us','physics_update_thread_cpu_us','startup_to_clock_s','shutdown_s','peak_task_sum_rss_bytes','sensor_rate_measurement']
with (out/'benchmarks.csv').open('w') as f:
 w=csv.DictWriter(f,fieldnames=fields,lineterminator='\n');w.writeheader();w.writerows({k:r[k] for k in fields} for r in rows)
print([(r['run'],r['profile'],r['target_rtf'],round(r['average_rtf'],3),r['sensor_rate_measurement']) for r in rows])
