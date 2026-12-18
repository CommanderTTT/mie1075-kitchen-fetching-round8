"""Report figures, completed results only; no discarded failures or missing-as-zero."""
from pathlib import Path
import os,json,collections
R=Path(__file__).resolve().parents[1];os.environ['MPLCONFIGDIR']=str(R/'log/stage4/matplotlib');import matplotlib;matplotlib.use('Agg');import matplotlib.pyplot as plt;import numpy as np
out=R/'docs/verification/stage4/expanded_20261026';stats=json.load(open(out/'statistics.json'));rows=json.load(open(out/'expanded_metrics.json'));valid=[r for r in rows if r['valid_physical_trial']];plots=out/'plots';plots.mkdir(exist_ok=True)
fig,axes=plt.subplots(1,3,figsize=(13,4))
for ax,key in zip(axes,['position','yaw','object']):
 groups=[g for g in stats['groups'] if list(g['factors'])==[key]];names=[g['factors'][key] for g in groups];p=[g['fraction'] for g in groups];err=np.array([[g['fraction']-g['wilson95'][0],g['wilson95'][1]-g['fraction']] for g in groups]).T;ax.bar(names,p,yerr=err,capsize=5);ax.set_ylim(0,1.1);ax.set_title(key);ax.set_ylabel('Strict success fraction, Wilson95%')
 for i,g in enumerate(groups):ax.text(i,.99,f"{g['successes']}/{g['n']}",ha='center')
fig.suptitle('Original-profile yellow-cylinder cohort; fixed scenarios, limited repetitions');fig.tight_layout();fig.savefig(plots/'factor_success.png',dpi=160);plt.close(fig)
fig,axes=plt.subplots(1,2,figsize=(12,4));stages=collections.Counter(r['failure_stage'] for r in valid if r['classification']!='success');axes[0].bar(list(stages),list(stages.values()));axes[0].tick_params(axis='x',labelrotation=18);axes[0].set_ylabel('Failed missions');axes[0].set_title('All valid task failures retained')
for status,color in [('success','tab:green'),('failed','tab:red')]:
 rr=[(i,r) for i,r in enumerate(valid,1) if r['classification']==status];axes[1].scatter([i for i,r in rr],[r['wall_seconds'] for i,r in rr],label=status,c=color)
axes[1].set_xlabel('Valid trial order');axes[1].set_ylabel('Wall seconds incl startup/cleanup');axes[1].legend();axes[1].set_title('Early failures are not faster completion');fig.tight_layout();fig.savefig(plots/'failures_and_runtime.png',dpi=160);plt.close(fig)
fig,ax=plt.subplots(figsize=(9,4));groups=[g for g in stats['groups'] if len(g['factors'])==3];labels=[''.join(g['factors'].values()) for g in groups];ax.bar(labels,[g['successes'] for g in groups]);ax.set_ylabel('Strict successes');ax.set_xlabel('Position /yaw /object');
for i,g in enumerate(groups):ax.text(i,g['successes']+.05,f"n={g['n']}",ha='center')
fig.tight_layout();fig.savefig(plots/'cell_counts.png',dpi=160);plt.close(fig)
