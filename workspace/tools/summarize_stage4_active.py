#!/usr/bin/env python3
"""Derive report-ready evidence from finished trials. No commands or threshold tuning."""
import os,json,math,csv,hashlib,collections
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
os.environ.setdefault('MPLCONFIGDIR',str(Path(__file__).resolve().parents[1]/'log/stage4/matplotlib'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
R=Path(__file__).resolve().parents[1];out=R/'docs/verification/stage4/active_vision_20261026';root=R/'log/stage4/active_vision_20261026';runrows=[]
pointers=['pilot_session.json','pilot_retry_session.json','pilot_final_session.json','test_510_session.json','test_511_session.json']
for pointer in pointers:
 s=Path(json.load(open(root/pointer))['session']);ev=json.load(open(s/'events.json'));resources=json.load(open(s/'resources.json'));outcome=json.load(open(s/'outcome.json'));begins=[x for x in ev if x['kind']=='motion_begin'];ends=[x for x in ev if x['kind']=='motion_end'];motiontime=sum(b['sim']-a['sim'] for a,b in zip(begins,ends));captures=[x for x in ev if x['kind']=='capture'];lastsim=ev[-1]['sim'];firstsim=ev[0]['sim'];wallspan=ev[-1]['wall']-ev[0]['wall'];text=(s/'startup.log').read_text().splitlines();interrupts=[i+1 for i,l in enumerate(text) if 'SIGINT' in l or 'user interrupted' in l];seg=[i+1 for i,l in enumerate(text) if 'Segmentation fault' in l];result=json.load(open(s/'result.json'));physical=[]
 for f in sorted((s/'selected').glob('*.evaluation.json')) if (s/'selected').exists() else []:
  e=json.load(open(f));truth={x['name']:x for x in e['truth']['message']['pose']};physical.append({'view':e['view'],'stamp':e['observation_sim'],'truth_delta':e['truth_minus_observation_sim'],'objects':{c:truth[c] for c in ['workpiece','blue_box','green_cylinder']}})
 stable={}
 for obj in ['workpiece','blue_box','green_cylinder']:
  pts=[np.array([p['objects'][obj]['position'].get(k,0) for k in 'xyz']) for p in physical];rots=[Rotation.from_quat([p['objects'][obj]['orientation'].get(k,1 if k=='w' else 0) for k in ['x','y','z','w']]) for p in physical]
  if pts:stable[obj]={'max_displacement_from_initial_mm':max(np.linalg.norm(p-pts[0]) for p in pts)*1000,'max_rotation_from_initial_deg':max((rots[0].inv()*rot).magnitude()*180/math.pi for rot in rots)}
 counts=collections.Counter((r['result'].get('requested_class'),r['result'].get('status')) for r in json.load(open(s/'perception_results.json')));scene=json.load(open(s/'manifest.json'));runrows.append({'pointer':pointer,'scene':scene['id'],'split':scene['split'],'session':str(s),'outcome':outcome,'runtime':result,'motion_executions_started':len(begins),'motion_executions_completed':len(ends),'motion_sim_seconds':motiontime,'observation_sim_span':captures[-1]['stamp']-captures[0]['stamp'] if captures else None,'active_event_sim_span':lastsim-firstsim,'active_event_wall_span':wallspan,'rtf_over_active_events':(lastsim-firstsim)/wallspan if wallspan else None,'dense_checked_states':sum(x['states'] for x in ev if x['kind']=='plan_checked'),'reported_planner_seconds_sum':sum(x['planning_time'] for x in ev if x['kind']=='plan_checked'),'source_joint_age_sim_max':max([x['age_sim'] for x in ev if x['kind']=='fresh_start_state'],default=None),'cpu_system_peak_percent':max(x['cpu_percent'] for x in resources),'task_sum_rss_peak_gib':max(x['task_sum_rss_bytes'] for x in resources)/2**30,'host_memory_peak_percent':max(x['host_memory_percent'] for x in resources),'nvidia_samples':sorted({x.get('nvidia_gpu') for x in resources if x.get('nvidia_gpu')}),'renderer_probe':(s/'renderer.log').read_text(),'shutdown':{'first_interrupt_line':min(interrupts) if interrupts else None,'segfault_lines':seg,'all_after_shutdown':bool(seg and interrupts and min(seg)>min(interrupts))},'gui':json.load(open(s/'gui_window.json')) if (s/'gui_window.json').exists() else None,'physical_capture_stability':stable,'physical_captures':physical,'live_status_counts':[{'class':c,'status':st,'messages':v} for (c,st),v in counts.items()]})
 # Small exact evidence needed to reproduce/diagnose; bulky frames/logs remain local.
 selected=out/'runtime_selected'/pointer.replace('_session.json','');selected.mkdir(parents=True,exist_ok=True)
 for name in ['outcome.json','events.json','approved_routes.json','gui_window.json','sensor_rate_audit.json','result.json','shutdown_signals.json']:
  if (s/name).exists():(selected/name).write_bytes((s/name).read_bytes())
(out/'runtime_summary.json').write_text(json.dumps(runrows,indent=2)+'\n')
records=json.load(open(R/'datasets/stage4_active_test_v1/records.json'));old=[]
for folder in ['datasets/perception_stage2','datasets/stage4_taskview_v1','datasets/stage4_roi_v1','datasets/stage4_active_development_partial']:
 for r in json.load(open(R/folder/'records.json')):
  old.append(hashlib.sha256(np.load(r['capture'])['rgb'].tobytes()).hexdigest())
assert not any(r['rgb_sha256'] in old for r in records)
(out/'test_provenance.json').write_text(json.dumps({'test_frames':len(records),'independent_layouts':sorted({r['arrangement'] for r in records}),'views_per_layout':4,'old_or_development_rgb_duplicates':0,'truth_alignment_max_sim_seconds':max(abs(r['truth_minus_observation_sim']) for r in records),'labels_policy':'same depth-matched analytic CAD >=40px/5% and8mm agreement; evaluation only','all_records':records},indent=2)+'\n')
rows=json.load(open(out/'independent_test/requests.json'));summary=json.load(open(out/'independent_test/summary.json'));fusion=json.load(open(out/'independent_test/fusion.json'));paired={}
for cls in ['yellow_cylinder','blue_box']:
 methods={m:{r['sample']:r for r in rows if r['method']==m and r['class']==cls and r['accurate_20mm']} for m in ['baseline','yolo11','class_color','class_yolo']};common=set.intersection(*(set(x) for x in methods.values()));paired[cls]={'common_accurate_samples_all4':sorted(common),'mean_error_on_same_samples_mm':{m:float(np.mean([r[n]['error_mm'] for n in common])) if common else None for m,r in methods.items()}}
(out/'paired_errors.json').write_text(json.dumps(paired,indent=2)+'\n');(out/'nonprimary_successes.json').write_text(json.dumps([r for r in rows if r['result']['success'] and not r['accurate_20mm']],indent=2)+'\n')
with (out/'comparison.csv').open('w') as f:w=csv.DictWriter(f,fieldnames=list(summary[0]),lineterminator='\n');w.writeheader();w.writerows(summary)
fig,axes=plt.subplots(1,2,figsize=(11,4))
for ax,cls in zip(axes,['yellow_cylinder','blue_box']):
 rr=[r for r in summary if r['class']==cls and r['scope']=='ALL'];ax.bar([r['method'] for r in rr],[r['accurate_20mm'] for r in rr]);ax.set_ylim(0,8);ax.set_title(cls);ax.set_ylabel('IoU>=0.5 and position error<20mm /8 visible');ax.tick_params(axis='x',labelrotation=15)
fig.suptitle('Two held-out layouts x four actual camera poses; small correlated sample');fig.tight_layout();fig.savefig(out/'localization_comparison.png',dpi=150);plt.close(fig)
print(json.dumps({'trials':[(r['scene'],r['outcome']['active_observation_physical_pass'],r['motion_executions_completed'],r['rtf_over_active_events']) for r in runrows],'paired':paired},indent=2))
