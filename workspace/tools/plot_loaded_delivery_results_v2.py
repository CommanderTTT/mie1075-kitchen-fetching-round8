#!/usr/bin/env python3
"""Generate report tables/figures without ROS or simulation."""
from pathlib import Path
import json,csv,collections,math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
R=Path(__file__).resolve().parents[1];D=R/'docs/verification/kitchen_objects_transport_delivery_v2';trials=json.load(open(D/'trials.json'));missions=json.load(open(D/'full_mission_metrics.json'));outcomes=[]
infra={'T02_bottle_loaded_navigation':'class-name contact watchdog defect; actual payload retained','T04_bottle_upper_grasp_carry':'empty release-seed launch parameter type','T04b_bottle_upper_carry_retry':'same launch parameter fault','T08_salt_side_winding_carry':'91% WSL memory guard; T04 orphan GUI'}
for t in trials:
 assert t['status']=='finished';v=json.load(open(D/t['id']/'physical_result.json'));p=D/t['id']/'placement_result.json';place=json.load(open(p)) if p.exists() else {};reason=(t.get('outcome',{}).get('result') or {}).get('result',{}).get('failure_reason','');category='unclassified'
 if t['kind']=='mission':category='complete_mission_pass' if place.get('full_mission_acceptance') else 'complete_mission_failure'
 elif t['id'] in infra:category='software_or_startup_resource_abort';reason=infra[t['id']]
 elif t['id']=='T10_bottle_side_release_yaw80':category='incomplete_physical_evidence';reason='controller succeeded, Gazebo recorder shadowed by goal-height variable'
 elif place.get('focused_placement_acceptance'):category='focused_placement_pass'
 elif v['pickup_physical_acceptance']:category='focused_pickup_hold_or_short_nav_pass'
 elif v['forbidden_contacts']:category='physical_task_failure';reason='forbidden payload/wrist contact despite controller success'
 elif t['id']=='T06_bottle_upper_navigation':category='physical_task_failure';reason='Nav2 collision-ahead/patience, safely stopped'
 outcomes.append({'id':t['id'],'kind':t['kind'],'class':v['class'],'source_commit':t['source_commit'],'category':category,'reason':reason,'performance_confounded_by_T04_orphan':t['id'] in ['T04b_bottle_upper_carry_retry','T05_bottle_upper_launch_fixed','T06_bottle_upper_navigation','T07_bottle_clearance_gentle_nav','T08_salt_side_winding_carry']})
assert all(r['category']!='unclassified' for r in outcomes);counts=dict(collections.Counter(x['category'] for x in outcomes));(D/'trial_outcomes.json').write_text(json.dumps({'counts':counts,'rows':outcomes,'warning':'heterogeneous engineering versions/stages; not a reliability-rate denominator'},indent=2)+'\n')
with (D/'trial_outcomes.csv').open('w') as f:w=csv.DictWriter(f,fieldnames=list(outcomes[0]),lineterminator='\n');w.writeheader();w.writerows(outcomes)
fig,axes=plt.subplots(2,2,figsize=(11,7));labels=[m['id'].split('_')[0] for m in missions]
for ax,key,title,unit in zip(axes.flat,['wall_including_startup_cleanup_s','average_rtf_after_sim5','held_relative_axis_peak_deg','post_stow_upright_sim_s'],['Wall time incl. startup / stability / cleanup','Measured RTF after simulation t=5','Held relative-axis peak (before opening)','Strict upright stability before shutdown'],['s','sim/wall','degrees','sim s']):
 vals=[m[key] for m in missions];ax.bar(labels,vals,color=['#e8a230','#e8a230','#9366aa','#9366aa']);ax.set(title=title,ylabel=unit);ax.grid(axis='y',alpha=.2)
 for i,v in enumerate(vals):ax.text(i,v,f'{v:.3f}',ha='center',va='bottom',fontsize=9)
fig.suptitle('Controlled two-object deliveries: 2 classes x 2 arrangements (n=4), not a general reliability estimate');fig.tight_layout();fig.savefig(D/'full_mission_comparison.png',dpi=180);plt.close(fig)
fig,axes=plt.subplots(2,1,figsize=(10,6),sharex=True)
for m in missions:
 rows=json.load(open(D/m['id']/'object_timeseries.json'));t0=rows[0]['sim'];axes[0].plot([r['sim']-t0 for r in rows],[r['position'][2] for r in rows],label=m['id'].split('_')[0]+' '+m['class']);axes[1].plot([r['sim']-t0 for r in rows],[r['tilt_deg'] for r in rows])
axes[0].set(ylabel='Actual object origin world Z (m)',title='Independent physics poses; nominal support heights differ by class');axes[1].set(xlabel='Simulation time since first pose (s)',ylabel='Directed cap-up tilt (degrees)');axes[0].legend(fontsize=8);axes[0].grid(alpha=.2);axes[1].grid(alpha=.2);fig.tight_layout();fig.savefig(D/'full_mission_physical_timeseries.png',dpi=180);plt.close(fig)
print(json.dumps({'total':len(trials),'focused':sum(t['kind']!='mission' for t in trials),'missions':len(missions),'counts':counts},indent=2))
