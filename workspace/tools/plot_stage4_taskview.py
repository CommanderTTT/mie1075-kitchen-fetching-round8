#!/usr/bin/env python3
"""Report-ready plots from frozen test metrics; no inference or ROS."""
import os,json
from pathlib import Path
import numpy as np
R=Path(__file__).resolve().parents[1];os.environ.setdefault('MPLCONFIGDIR',str(R/'log/stage4/matplotlib'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
out=R/'docs/verification/stage4/taskview_yolo_20261026';rows=json.load(open(out/'test_summary.json'))['rows'];lat=json.load(open(out/'isolated_latency.json'))['summary'];names=['baseline','old_yolo11','new_yolo11'];rr=[next(x for x in rows if x['method']==m and x['class']=='yellow_cylinder') for m in names];ll=[next(x for x in lat if x['method']==m) for m in names];x=np.arange(3);fig,axs=plt.subplots(1,3,figsize=(13,4));axs[0].bar(x-.18,[r['precision'] for r in rr],width=.36,label='precision');axs[0].bar(x+.18,[r['recall'] for r in rr],width=.36,label='recall');axs[0].set_ylim(0,1.1);axs[0].legend();axs[0].set_ylabel('Detection at IoU >= .5; YOLO conf .25');vals=[r['correct_target_valid_localizations'] for r in rr];axs[1].bar(x,vals,color=['#4477aa','#cc6677','#228833']);axs[1].set_ylim(0,44);axs[1].set_ylabel('Correct target + valid RGB-D / 40 visible')
for i,v in enumerate(vals):axs[1].text(i,v+.6,f'{v}/40',ha='center')
axs[2].bar(x,[r['detector_median_ms'] for r in ll]);axs[2].set_ylabel('Detector-only median latency (ms), CPU8')
for ax in axs:ax.set_xticks(x,['Colour/shape','Old YOLO11','New YOLO11']);ax.grid(axis='y',alpha=.2)
fig.suptitle('48 matched test views, 6 unseen arrangements; 40 yellow-positive + 8 absent frames');fig.tight_layout();fig.savefig(out/'yellow_test_comparison.png',dpi=170);plt.close(fig)
