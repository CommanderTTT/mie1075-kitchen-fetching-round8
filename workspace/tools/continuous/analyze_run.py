#!/usr/bin/env python3
"""Sampled timing/resource/freshness evidence; no runtime controls."""
import json,argparse,re,numpy as np
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--trial',type=Path,required=True);p.add_argument('--report',default='runtime_analysis.json');a=p.parse_args();trial=a.trial;raw=Path(json.loads((trial/'session.json').read_text())['session']);output=trial/a.report;assert not output.exists()
def rows(f):
 if not f.exists():return []
 result=[]
 for line in f.open():
  try:result.append(json.loads(line))
  except ValueError:pass
 return result
E=rows(raw/'continuous_events.jsonl');J=rows(raw/'continuous_journal/joints.jsonl');TF=rows(raw/'continuous_journal/tf_snapshots.jsonl');resources=json.loads((raw/'resources.json').read_text());start=next((x for x in E if x['event']=='external_request'),E[0]);end=E[-1];active=[x for x in resources if start['monotonic']<=x['wall']<=end['monotonic']];cpu=[x['cpu_percent'] for x in active];memory=[x['available_bytes'] for x in active];rss=[x['task_sum_rss_bytes'] for x in active];joint_age=[];tf_age=[]
for row in J:
 if not start['sim']<=row['sim']<=end['sim']:continue
 msg=row['msg']
 if not any('ur5e_' in n for n in msg['name']):continue
 stamp=msg['header']['stamp']['sec']+msg['header']['stamp']['nanosec']*1e-9;joint_age.append(row['sim']-stamp)
for row in TF:
 if not start['sim']<=row['sim']<=end['sim']:continue
 for frame,msg in row['transforms'].items():
  stamp=msg['header']['stamp']['sec']+msg['header']['stamp']['nanosec']*1e-9
  if frame=='base_footprint<-ur5e_tool0':tf_age.append(row['sim']-stamp)
def stats(v):return {'samples':len(v),'mean':float(np.mean(v)),'median':float(np.median(v)),'p95':float(np.percentile(v,95)),'min':float(min(v)),'max':float(max(v))} if v else None
gpu=[]
for x in active:
 m=re.search(r'(\d+)\s*%.*?(\d+)\s*MiB',x.get('nvidia_gpu',''))
 if m:gpu.append({'utilization_percent':int(m[1]),'memory_mib':int(m[2])})
wall=end['monotonic']-start['monotonic'];report={'active_wall_s':wall,'active_sim_s':end['sim']-start['sim'],'active_rtf':(end['sim']-start['sim'])/wall,'cpu_percent_all_allocated_logical_processors':stats(cpu),'task_sum_RSS_GiB_includes_shared_pages':stats([x/2**30 for x in rss]),'WSL_available_GiB':stats([x/2**30 for x in memory]),'WSL_memory_percent':stats([x['host_memory_percent'] for x in active]),'NVML_gpu_utilization_partial_WSL_D3D12_accounting':stats([x['utilization_percent'] for x in gpu]),'NVML_gpu_memory_MiB_partial_accounting':stats([x['memory_mib'] for x in gpu]),'sampled_external_arm_joint_source_age_sim_s':stats(joint_age),'sampled_tool_TF_age_sim_s':stats(tf_age),'freshness_scope':'observer decimated10Hz-wall joint/5Hz-wall TF samples; external reception does not prove internal CSM processing. Successful native execute separately requires processed current state<=.5sim and start consistency<=.01rad. No raw publisher-rate claim from decimated samples.','physics_update_probe':stats([x['mean_update_wall_us'] for x in rows(raw/'physics_profile.jsonl') if 'mean_update_wall_us' in x]),'perception_routes':{'salt_jar':'initial YOLO11 then close-range classical','mustard_bottle':'classical with preserved body/cap physical-instance association','tea_box':'classical RGB-D cuboid route'},'shutdown_separate_from_mission':True};output.write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
