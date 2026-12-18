#!/usr/bin/env python3
"""Figures from saved independent physical results; no robot control."""
import os,json
from pathlib import Path
R=Path(__file__).resolve().parents[1];D=Path(os.environ.get('THREE_OBJECT_EVIDENCE_ROOT',str(R/'docs/verification/three_object_completion_20261028'))).resolve();cache=Path(os.environ.get('THREE_OBJECT_LOG_ROOT',str(R/'log/three_object_completion')))/'mpl_cache';cache.mkdir(exist_ok=True);os.environ.setdefault('MPLCONFIGDIR',str(cache))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np
rows=json.load(open(D/'trial_metrics.json'));source=json.load(open(D/'FINAL_IMPLEMENTATION.json'))['source_commit'];formal=[r for r in rows if r['kind']=='mission'];freeze=json.load(open(D/'FINAL_IMPLEMENTATION.json'));final=[r for r in formal if r.get('control_source_commit',r['source_commit'])==source and (not freeze.get('cohort') or r.get('cohort')==freeze['cohort'])];accepted=[r for r in final if r['full_initial_point_success']]
if formal:
 fig,ax=plt.subplots(figsize=(10,4));x=np.arange(len(formal));ax.bar(x,[r['wall_seconds'] for r in formal],color=['#238b45' if r['full_initial_point_success'] else '#cb181d' for r in formal]);ax.set_xticks(x,[r['id'].split('_')[0]+'\n'+r['class'].replace('_',' ')+' '+r['arrangement'] for r in formal],fontsize=8);ax.set_ylabel('Wall seconds incl. startup/cleanup');ax.set_title('All full attempts retained; different source cohorts are not pooled reliability');fig.tight_layout();fig.savefig(D/'all_full_attempts.png',dpi=160);plt.close(fig)
if accepted:
 fig,ax=plt.subplots(figsize=(10,8));boxes=json.load(open(R/'src/mobile_manipulator_gazebo/config/kitchen_scene.json'))['boxes'];seen=set()
 for b in boxes:
  if b['model']=='ground_plane' or b['id']=='kitchen_floor':continue
  x,y,_=b['center'];sx,sy,_=b['size'];key=(x,y,sx,sy)
  if key in seen:continue
  seen.add(key);ax.add_patch(Rectangle((x-sx/2,y-sy/2),sx,sy,facecolor='lightgrey',edgecolor='grey',alpha=.35))
 for r in accepted:
  session=Path(r['raw_session']);poses=json.load(open(session/'poses_ground_truth.json'));initial=json.load(open(session/'initial_request.json'));path=[]
  shutdown=json.load(open(session/'shutdown_signals.json'))['signals'];stop_wall=min((v['wall'] for v in shutdown),default=float('inf'))
  for row in poses:
   if row['wall']<initial['wall'] or row['wall']>=stop_wall:continue
   body=next((o for o in row['data'] if o['name']=='mobile_manipulator'),None)
   if body:path.append([body['position'].get(k,0) for k in 'xy'])
  path=np.array(path);ax.plot(path[:,0],path[:,1],linewidth=1,label=r['class']+' '+r['arrangement']+' R'+str(r.get('repetition',0)))
 ax.scatter([-4,0,2.5,4.5,4.5],[0,2.5,2.5,3.18,-3.2],c=['black','orange','orange','blue','red'],s=35,zorder=10);ax.set(xlim=(-5,6.5),ylim=(-5.5,5.5),xlabel='World x (m)',ylabel='World y (m)',title='Final source: actual continuous base motion\nSimulator truth is independent evaluation only');ax.set_aspect('equal');ax.legend(fontsize=7,loc='lower left');fig.tight_layout();fig.savefig(D/'final_actual_navigation_paths.png',dpi=170);plt.close(fig)
 fig,axes=plt.subplots(2,3,figsize=(13,6),sharex=True)
 for i,cls in enumerate(['mustard_bottle','salt_jar','tea_box']):
  for r in accepted:
   if r['class']!=cls:continue
   p=json.load(open(D/r['id']/'object_timeseries.json'));initial=json.load(open(Path(r['raw_session'])/'initial_request.json'));data=[v for v in p if v['sim']>=initial['sim']];t=np.array([v['sim']-initial['sim'] for v in data]);axes[0,i].plot(t,[v['position'][2] for v in data],label=r['arrangement']+' R'+str(r.get('repetition',0)));axes[1,i].plot(t,[v['tilt_deg'] for v in data],label=r['arrangement']+' R'+str(r.get('repetition',0)))
  axes[0,i].set_title(cls);axes[0,i].set_ylabel('Object centre z (m)');axes[1,i].set_ylabel('Directed tilt (deg)');axes[1,i].set_xlabel('Simulation seconds after request');axes[1,i].grid(alpha=.2)
  if axes[0,i].get_legend_handles_labels()[0]:axes[0,i].legend(title='Layout')
  else:axes[0,i].text(.5,.5,'No accepted final-source sample',ha='center',va='center',transform=axes[0,i].transAxes,fontsize=9)
 fig.suptitle('Actual physical object trajectories; release/retreat stability checked separately');fig.tight_layout();fig.savefig(D/'final_object_height_tilt.png',dpi=170);plt.close(fig)
print('Saved figures for',len(accepted),'accepted final-source missions; no unexecuted cases plotted')
