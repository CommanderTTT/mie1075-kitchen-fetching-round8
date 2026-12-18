#!/usr/bin/env python3
"""Label source-time dynamic wrist captures. Truth only labels/evaluation."""
import argparse,json,hashlib
from pathlib import Path
import numpy as np,cv2
from scipy.spatial.transform import Rotation
from stage4_visible_surface import render_depth
R=Path(__file__).resolve().parents[1];p=argparse.ArgumentParser();p.add_argument('--decision-frames-only',action='store_true');p.add_argument('--pointers',nargs='+',required=True);p.add_argument('--output',required=True);a=p.parse_args();out=R/a.output;assert out.is_relative_to(R) and not out.exists();out.mkdir(parents=True);records=[]
def rot(q):return Rotation.from_quat([q.get(k,1 if k=='w' else 0) for k in ['x','y','z','w']]).as_matrix()
for pointer in a.pointers:
 s=Path(json.load(open(R/pointer))['session']);manifest=json.load(open(s/'manifest.json'));group=manifest['id'];dest=out/'images';dest.mkdir(exist_ok=True)
 for f in sorted((s/'selected').glob('*.npz')):
  if a.decision_frames_only and f.stem=='initial' and (f.parent/'decision_initial.npz').exists():continue
  d=np.load(f);ev=json.load(open(f.with_suffix('.evaluation.json')));truth={x['name']:x for x in ev['truth']['message']['pose']};t=ev['map_from_base_at_source']['transform'];rb=rot(t['rotation']);tb=np.array([t['translation'][k] for k in 'xyz']);rc=rb@d['transform'][:3,:3];tc=tb+rb@d['transform'][:3,3];h,w=d['depth'].shape;yy,xx=np.indices((h,w));rays=np.column_stack(((xx.ravel()-d['k'][2])/d['k'][0],(yy.ravel()-d['k'][5])/d['k'][4],np.ones(h*w)));anns=[];quality=[];preview=d['rgb'].copy()
  for obj in manifest['objects']:
   gt=truth[obj['name']];ro=rot(gt['orientation']);to=np.array([gt['position'].get(k,0) for k in 'xyz']);expected=render_depth(rays@rc.T@ro,(tc-to)@ro,obj['class'],obj['dimensions']).reshape(h,w);projected=np.isfinite(expected);mask=projected&np.isfinite(d['depth'])&(abs(expected-d['depth'])<.008);v,u=np.nonzero(mask);frac=float(len(u)/max(1,projected.sum()));q={'class':obj['class'],'visible_pixels':len(u),'projected_pixels':int(projected.sum()),'visible_fraction':frac,'label':False}
   if len(u)>=40 and frac>=.05 and np.ptp(u)>=3 and np.ptp(v)>=3:
    box=[int(u.min()),int(v.min()),int(u.max()+1),int(v.max()+1)];q['label']=True;pos=rb.T@(to-tb);orientation=Rotation.from_matrix(rb.T@ro).as_quat();anns.append({'class':obj['class'],'bbox_xyxy':box,'position_base':pos.tolist(),'position_map':to.tolist(),'orientation_base':orientation.tolist(),'orientation_map':gt['orientation'],'visible_fraction':frac});cv2.rectangle(preview,tuple(box[:2]),tuple(box[2:]),(255,255,0),1)
   quality.append(q)
  name=f'g{group}_{f.stem}';cv2.imwrite(str(dest/(name+'.png')),d['rgb']);cv2.imwrite(str(out/(name+'_labels.png')),preview);records.append({'name':name,'arrangement':group,'split':manifest['split'],'view':('initial' if a.decision_frames_only and f.stem=='decision_initial' else f.stem),'capture':str(f),'capture_sha256':hashlib.sha256(f.read_bytes()).hexdigest(),'rgb_sha256':hashlib.sha256(d['rgb'].tobytes()).hexdigest(),'observation_sim':ev['observation_sim'],'map_from_base_at_source':ev['map_from_base_at_source'],'truth_minus_observation_sim':ev['truth_minus_observation_sim'],'annotations':anns,'quality':quality})
(out/'records.json').write_text(json.dumps(records,indent=2)+'\n');print('frames',len(records))
