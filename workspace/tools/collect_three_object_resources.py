#!/usr/bin/env python3
"""Measured resource/exit summary; never modifies processes or configuration."""
import argparse,json,os,shutil,statistics,subprocess
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--cohort',required=True);a=p.parse_args();D=Path(os.environ['THREE_OBJECT_EVIDENCE_ROOT']);trials=[t for t in json.load(open(D/'trials.json')) if t.get('cohort')==a.cohort and t['status']=='finished'];rows=[]
for t in trials:
 p=Path(t['folder'])/'session_resources.jsonl';samples=[json.loads(x) for x in p.read_text().splitlines()] if p.exists() else [];s=Path(t['session']);ss=json.load(open(s/'shutdown_signals.json')) if (s/'shutdown_signals.json').exists() else {};signals=ss.get('signals',[]);first=min((r['wall'] for r in signals),default=float('inf'));events=[json.loads(x) for x in (s/'process_events.jsonl').read_text().splitlines()] if (s/'process_events.jsonl').exists() else [];log=(s/'startup.log').read_text(errors='replace');exits=[]
 for e in events:
  if e['kind']!='exit' or not e['returncode']:continue
  status={**e,'after_first_shutdown_signal':e['wall']>=first,'intentional_signal_to_pid':[r for r in signals if r['pid']==e['pid']]}
  if e['returncode']==-15 and 'gazebo' in e['name']:status['launch_log_sigterm_evidence']=any('SIGTERM' in line and 'gazebo' in line for line in log.splitlines())
  exits.append(status)
 cpu=[statistics.mean(r['cpu_percent_per_core']) for r in samples if r['cpu_percent_per_core']];rows.append({'trial':t['id'],'samples':len(samples),'system_wsl_cpu_mean_percent':statistics.mean(cpu) if cpu else None,'system_wsl_cpu_peak_percent':max(cpu) if cpu else None,'peak_task_sum_rss_gib':max((r['sum_owned_rss_bytes']/2**30 for r in samples),default=None),'min_wsl_available_gib':min((r['available_bytes']/2**30 for r in samples),default=None),'max_swap_used_gib':max((r['swap_used_bytes']/2**30 for r in samples),default=None),'nonzero_exit_records':exits,'first_shutdown_wall':first if signals else None,'driver_signal_escalated':ss.get('escalated')})
result={'cohort':a.cohort,'trials':rows,'resource_scope':'System CPU is average across allocated WSL logical processors, not whole Windows host. Sum RSS double-counts shared pages; WSL available memory is separate. Existing swap allocation is not proof of active thrashing.','disk_snapshot_bytes':{p:dict(zip(['total','used','free'],shutil.disk_usage(p))) for p in ['/','/mnt/c','/mnt/d']}}
try:
 q=subprocess.run(['nvidia-smi','--query-gpu=name,driver_version,memory.used,utilization.gpu,temperature.gpu','--format=csv,noheader,nounits'],capture_output=True,text=True,timeout=8);result['gpu_snapshot']={'returncode':q.returncode,'stdout':q.stdout,'stderr':q.stderr,'scope':'Single snapshot only, NOT peak/mean mission utilization; WSL/WDDM counters may be N/A or incomplete. Gazebo adapter verified separately in raw renderer.log.'}
except (OSError,subprocess.TimeoutExpired) as e:result['gpu_snapshot']={'unavailable':str(e)}
root=D/'summaries';root.mkdir(exist_ok=True);(root/(a.cohort+'_resources_and_exits.json')).write_text(json.dumps(result,indent=2)+'\n');print('trials',len(rows),'saved',root)
