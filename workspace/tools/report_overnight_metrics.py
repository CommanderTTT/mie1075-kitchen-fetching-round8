#!/usr/bin/env python3
"""Generate reporting tables from saved trials; never executes robot commands."""
import csv,json,statistics,collections,os
from pathlib import Path
R=Path(__file__).resolve().parents[1]; D=R/'docs/verification/stage4/overnight_reliability_speed'
rows=json.load(open(D/'metrics.json'));table=[]
for x in rows:
 p=x.get('full_verification',{});g=x.get('grasp',{});f=Path(next(t['folder'] for t in json.load(open(D/'trials.json')) if t['id']==x['id']))
 place=json.load(open(f/'physical.json')) if (f/'physical.json').exists() else p.get('physical',{})
 table.append(dict(id=x['id'],kind=x['kind'],profile=x['profile'],rtf=x.get('active_rtf',x.get('steady_rtf')),wrapper_wall_s=x['wall_seconds'],action_success=x.get('action_success'),physical_lift=g.get('physical_lift_and_retreat_verified'),release_retreat=place.get('physical_placement_verified'),strict_full=p.get('full_end_to_end_acceptance'),stable_sim_s=place.get('observed_post_action_sim_seconds'),arm_cache_max_age_sim_ms=x.get('internal_arm_age_sim_ms',{}).get('max'),tf_wait_max_wall_ms=x.get('timestamped_tf_wait_wall_ms',{}).get('max'),transport_tilt_max_deg=x.get('phase_tilt_degrees',{}).get('NAVIGATE_TO_PLACE',{}).get('max'),configuration_aborted=x['configuration_aborted']))
with (D/'comparison.csv').open('w') as f:
 w=csv.DictWriter(f,fieldnames=table[0],lineterminator="\n");w.writeheader();w.writerows(table)
# Process CPU uses one core = 100%; unlike overall host utilization.
procs=[]
for x in json.load(open(D/'trials.json')):
 p=Path(x['folder'])/'process_profile.json'
 if not p.exists():continue
 j=json.load(open(p));values=collections.defaultdict(list)
 for sample in j.get('samples',[]):
  for q in sample['processes']:
   if q['cpu_core_percent'] is not None:values[q['pid']].append(q['cpu_core_percent'])
 for pid,v in values.items():
  label=j.get('labels',{}).get(str(pid),{});procs.append({'id':x['id'],'pid':pid,'name':label.get('name'),'mean_core_percent':statistics.mean(v),'peak_core_percent':max(v),'command':' '.join(label.get('command',[]))})
(D/'process_cpu_summary.json').write_text(json.dumps(sorted(procs,key=lambda x:(x['id'],-x['mean_core_percent'])),indent=2)+'\n')
os.environ.setdefault('MPLCONFIGDIR',str(R/'log/stage4/overnight_reliability_speed/matplotlib'))
# Plot only observed throughput, separating static workloads and active missions.
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
fig,axs=plt.subplots(2,1,figsize=(11,8),layout='constrained')
for ax,static in zip(axs,[True,False]):
 a=[x for x in table if (x['kind']=='static')==static and x['rtf'] is not None and not x['configuration_aborted']];ax.barh([x['id'] for x in a],[x['rtf'] for x in a]);ax.axvline(1,color='gray',ls='--');ax.set_xlabel('Measured real-time factor');ax.set_title('Static workload' if static else 'Active workload (different trees; see CSV)')
fig.savefig(D/'throughput.png',dpi=150)
print('Saved comparison.csv, process_cpu_summary.json, throughput.png')
