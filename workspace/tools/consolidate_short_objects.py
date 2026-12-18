#!/usr/bin/env python3
"""Recompute this round's evidence tables and plots; no simulator/control imports."""
import csv,hashlib,json,subprocess,sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
R=Path(__file__).resolve().parents[1];D=R/'docs/verification/kitchen_objects_execution_20261027';trials=json.load(open(D/'trials.json'));rows=[];manifest=[]
for t in trials:
 if t['status']!='finished':continue
 subprocess.run([sys.executable,str(R/'tools/verify_short_object_trial.py'),'--id',t['id']],check=True,stdout=subprocess.DEVNULL)
 s=Path(t['session']);v=json.load(open(D/t['id']/'physical_result.json'));clock=np.array(json.load(open(s/'clock.json')));active=clock[clock[:,1]>=5];rtf=float((active[-1,1]-active[0,1])/(active[-1,0]-active[0,0])) if len(active)>1 else None;resources=json.load(open(s/'resources.json'));checks=[json.load(open(p)) for p in s.glob('native_check_*.json')];g=json.load(open(s/'gui_visibility_audit.json')) if (s/'gui_visibility_audit.json').exists() else []
 row={'id':t['id'],'class':v['class'],'kind':t['kind'],'source_commit':t['source_commit'],'action_success':bool(v['action_outcome'].get('result',{}).get('result',{}).get('success')),'pickup_accepted':v['pickup_physical_acceptance'],'full_mission_accepted':False,'lift_clearance_m':v['max_lift_bottom_clearance_m'],'post_lift_observed_sim_s':v['post_lift_observed_sim_seconds'],'max_tilt_post_lift_deg':v['max_tilt_post_lift_deg'],'final_tilt_deg':v['final_pose']['tilt_deg'] if v['final_pose'] else None,'wall_including_cleanup_s':t['wall_seconds'],'measured_rtf_after_sim5':rtf,'host_cpu_mean_percent':float(np.mean([x['cpu_percent'] for x in resources])),'task_rss_peak_gib':max(x.get('task_sum_rss_bytes',0) for x in resources)/2**30,'min_available_gib':min(x['available_bytes'] for x in resources)/2**30,'native_checks':len(checks),'native_checks_passed':sum(bool(c.get('passed')) for c in checks),'native_samples':sum(c.get('samples',0) for c in checks),'gui_viewable_samples':sum(bool(x.get('viewable')) for x in g),'recorded_forbidden_target_contacts':len(v['forbidden_contacts']),'failure_reason':v['action_outcome'].get('result',{}).get('result',{}).get('failure_reason','')};rows.append(row)
 files=[]
 for name in ['outcome.json','manifest.json','source_snapshot.json','feedback.json','accepted_targets.json','target_requests.json','joint_states.json','contacts.json','poses_ground_truth.json','clock.json','execution_trajectories.json','tf_snapshots.json','resources.json','renderer.log','gui_visibility_audit.json']:
  p=s/name
  if p.exists():files.append(p)
 files+=list(s.glob('native_check_*'))+list(s.glob('kitchen_connected_*'))+list(s.glob('kitchen_placement_*'))
 manifest.append({'id':t['id'],'files':[{'path':str(p.relative_to(R)),'bytes':p.stat().st_size,'sha256':hashlib.sha256(p.read_bytes()).hexdigest()} for p in files]})
(D/'summary.json').write_text(json.dumps(rows,indent=2)+'\n');(D/'evidence_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
if rows:
 with (D/'trial_metrics.csv').open('w') as f:w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
fig,ax=plt.subplots(figsize=(10,4))
for name in ['P02_salt_contact_route_gui','P05_mustard_staged_gui','P07_salt_top_cap_gui','P08b_salt_top_release_gui','P09_mustard_side_transport_gui']:
 p=D/name/'object_timeseries.json'
 if p.exists():
  d=json.load(open(p));ax.plot([v['sim'] for v in d],[v['tilt_deg'] for v in d],label=name.split('_',1)[0])
ax.set(xlabel='Simulation time (s)',ylabel='Directed object tilt (degrees)',title='Independent physics evidence: tilt, including failed inversion');ax.legend();fig.tight_layout();fig.savefig(D/'physical_tilt.png',dpi=160);plt.close(fig)
print(json.dumps({'focused_sessions':len(rows),'missions':sum(r['kind']=='mission' for r in rows),'physical_pickup_passes':sum(r['pickup_accepted'] for r in rows),'wall_total_s':sum(r['wall_including_cleanup_s'] for r in rows)},indent=2))
