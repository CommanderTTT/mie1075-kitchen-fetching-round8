#!/usr/bin/env python3
"""Replay real saved RGB-D and reject the same view with top-cap evidence removed.
No simulation or control clients. Input must be a Stage3 frames directory in dev.
"""
import argparse,json,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/perception_stage2'))
from perception_stage2.core import process,color_candidates
p=argparse.ArgumentParser();p.add_argument('frames',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
assert a.frames.resolve().is_relative_to(ROOT) and a.output.resolve().is_relative_to(ROOT)
rows=[]
for path in sorted(a.frames.glob('*.npz'))[-8:]:
 d=np.load(path);result=process(d['rgb'],d['depth'],d['k'],d['transform'],'yellow_cylinder')
 # Remove high-z points using observed depth and optical TF, never ground truth.
 depth=d['depth'].copy();yy,xx=np.indices(depth.shape);k=d['k'];z=depth.astype(float);z[~np.isfinite(z)]=np.nan;points=np.stack(((xx-k[2])*z/k[0],(yy-k[5])*z/k[4],z),axis=-1)
 points=points@d['transform'][:3,:3].T+d['transform'][:3,3]
 mask=color_candidates(d['rgb'],'yellow_cylinder')[0]['mask']>0
 top=np.nanpercentile(points[:,:,2][mask & np.isfinite(z)],99.5)
 depth[points[:,:,2]>top-.025]=np.nan
 removed=process(d['rgb'],depth,d['k'],d['transform'],'yellow_cylinder')
 rows.append({'sample':path.name,'original':result,'observed_top_removed':removed})
assert len(rows)>0 and all(r['original']['success'] and r['original']['confidence']>=.65 for r in rows)
assert all(not r['observed_top_removed']['success'] or r['observed_top_removed']['confidence']<.65 for r in rows),'without cap evidence the Stage3 acceptance gate must reject'
a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps({'real_rgbd_replay':True,'cap_evidence_removal_rejected':True,'acceptance_rule':'success and confidence >=0.65; includes Stage3 score gate','samples':rows},indent=2)+'\n');print('PASS',len(rows),'originals accepted; all cap-removed views fail Stage3 gate')
