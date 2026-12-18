#!/usr/bin/env python3
"""Plots only measured frozen-cohort outcomes; missing cells remain explicitly untested."""
import argparse,json,os
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Patch
p=argparse.ArgumentParser();p.add_argument('--cohort',required=True);a=p.parse_args();D=Path(os.environ['THREE_OBJECT_EVIDENCE_ROOT']);s=json.load(open(D/'summaries'/(a.cohort+'.json')));rows=s['rows'];cells=list(s['cells']);fig,ax=plt.subplots(figsize=(9,4));colors={True:'#68b77b',False:'#dc7878',None:'#b8b8b8'}
for y,cell in enumerate(cells):
 c,l=cell.split('/')
 for rep in [1,2,3]:
  found=[r for r in rows if r['class']==c and r['layout']==l and r['repetition']==rep and r['status']=='finished'];color=colors[found[0]['strict_success']] if found else 'white';ax.add_patch(plt.Rectangle((rep-.5,y-.5),1,1,facecolor=color,edgecolor='#555'));ax.text(rep,y,'PASS' if found and found[0]['strict_success'] is True else 'INFRA' if found and not found[0].get('mission_began',True) else 'FAIL' if found and found[0]['strict_success'] is False else 'UNKNOWN' if found else 'NOT RUN',ha='center',va='center',fontsize=9)
ax.set(xlim=(.5,3.5),ylim=(5.5,-.5),xticks=[1,2,3],yticks=range(6),yticklabels=cells,xlabel='Predeclared repetition',title=a.cohort+' | complete fetching from (-4,0,yaw=0)');ax.legend(handles=[Patch(color=colors[True],label='Strict physical success'),Patch(color=colors[False],label='Failed attempt'),Patch(color='white',ec='#555',label='Not run')],loc='upper center',bbox_to_anchor=(.5,-.15),ncol=3);fig.tight_layout();fig.savefig(D/'summaries'/(a.cohort+'_matrix.png'),dpi=160);plt.close(fig)
valid=[r for r in rows if r['request_wall_s'] is not None and r['active_rtf'] is not None]
if valid:
 fig,axes=plt.subplots(1,2,figsize=(11,4));labels=[r['trial'].replace(a.cohort+'_','') for r in valid];xx=np.arange(len(valid))
 for ax,key,title in [(axes[0],'request_wall_s','Request-to-completion wall time (s)'),(axes[1],'active_rtf','Measured active mission RTF')]:ax.bar(xx,[r[key] for r in valid],color=[colors[r['strict_success']] for r in valid]);ax.set_xticks(xx,labels,rotation=75,ha='right',fontsize=7);ax.set_title(title);ax.grid(axis='y',alpha=.2)
 fig.tight_layout();fig.savefig(D/'summaries'/(a.cohort+'_runtime.png'),dpi=160);plt.close(fig)
print(D/'summaries')
