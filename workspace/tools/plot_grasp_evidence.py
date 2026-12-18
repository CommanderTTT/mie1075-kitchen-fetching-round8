#!/usr/bin/env python3
"""Plot measured joint feedback and commanded acceleration; no simulator launch."""
import os,json,argparse
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
os.environ.setdefault('MPLCONFIGDIR',str(ROOT/'log/grasp_stage3/matplotlib'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
p=argparse.ArgumentParser();p.add_argument('session',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args();assert a.output.resolve().is_relative_to(ROOT);a.output.parent.mkdir(parents=True,exist_ok=True)
rows=json.loads((a.session/'controller_states.json').read_text());assert rows
start=rows[0]['wall'];names=rows[0]['msg']['joint_names'];fig,axes=plt.subplots(3,1,figsize=(10,8),sharex=True)
for index,name in enumerate(names):
 for axis,(field,quantity) in zip(axes,[('feedback','positions'),('feedback','velocities'),('reference','accelerations')]):
  points=[(r['wall']-start,r['msg'][field][quantity][index]) for r in rows if len(r['msg'][field][quantity])>index]
  if points:axis.plot(*np.array(points).T,label=name.removeprefix('ur5e_').removesuffix('_joint'),linewidth=1)
for axis,label in zip(axes,['Feedback position (rad)','Feedback velocity (rad/s)','Reference acceleration (rad/s²)']):axis.set_ylabel(label);axis.grid(alpha=.3)
axes[0].legend(ncol=3,fontsize=8);axes[-1].set_xlabel('Wall time since recording start (s)');fig.suptitle(a.session.name+' — real controller messages');fig.tight_layout();fig.savefig(a.output,dpi=140);plt.close(fig)
