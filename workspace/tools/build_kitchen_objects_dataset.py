#!/usr/bin/env python3
"""Depth-verified analytic visible-surface labels. Simulator truth never enters inference."""
import json,hashlib,csv,argparse
from pathlib import Path
import numpy as np,cv2,yaml
from scipy.spatial.transform import Rotation
R=Path(__file__).resolve().parents[1];p=argparse.ArgumentParser();p.add_argument('--collection-root',type=Path,default=R/'log/kitchen_objects_quintic_20261027/data_collection');p.add_argument('--include-test',action='store_true');p.add_argument('--include-legacy-train',action='store_true');p.add_argument('--output',type=Path,default=R/'datasets/kitchen_objects_v2');p.add_argument('--config',type=Path,default=R/'config/kitchen_objects_dataset_v5.json');a=p.parse_args();allowed={r['group'] for r in json.loads(a.config.read_text())['scenes']};out=a.output.resolve();assert out.is_relative_to(R);out.mkdir(exist_ok=True);records=[];classes=['mustard_bottle','salt_jar'];registry=json.loads((R/'src/perception_stage2/perception_stage2/kitchen_objects.json').read_text())['objects'];ledger=json.loads((a.collection_root/'collection_ledger.json').read_text());seen={}
def rotation(q):return Rotation.from_quat([q.get(k,1 if k=='w' else 0) for k in ['x','y','z','w']]).as_matrix()
def render_depth(d,o,kind,dims):
 if kind in registry:
  spec=registry[kind]; result=np.full(len(d),np.inf)
  for part in spec['parts']:
   shifted=o.copy(); shifted[2]-=part['bottom']+part['height']/2-spec['height']/2
   result=np.minimum(result,render_depth(d,shifted,'cylinder',[part['radius'],part['height']]))
  return result
 if kind=='blue_box':
  half=np.array(dims)/2;inv=np.divide(1.,d,out=np.full_like(d,np.inf),where=abs(d)>1e-10);t0=(-half-o)*inv;t1=(half-o)*inv;near=np.max(np.minimum(t0,t1),axis=1);far=np.min(np.maximum(t0,t1),axis=1);return np.where((far>=near)&(near>.1),near,np.inf)
 radius,height=dims;aa=d[:,0]**2+d[:,1]**2;bb=2*(d[:,0]*o[0]+d[:,1]*o[1]);cc=o[0]**2+o[1]**2-radius**2;disc=bb*bb-4*aa*cc;result=np.full(len(d),np.inf)
 for sign in [-1,1]:
  t=(-bb+sign*np.sqrt(np.maximum(disc,0)))/np.maximum(2*aa,1e-20);z=o[2]+t*d[:,2];valid=(disc>=0)&(t>.1)&(abs(z)<=height/2);result=np.minimum(result,np.where(valid,t,np.inf))
 for cap in [-height/2,height/2]:
  t=np.divide(cap-o[2],d[:,2],out=np.full(len(d),np.inf),where=abs(d[:,2])>1e-10);x=o[0]+t*d[:,0];y=o[1]+t*d[:,1];valid=(t>.1)&(x*x+y*y<=radius*radius);result=np.minimum(result,np.where(valid,t,np.inf))
 return result
for item in ledger:
 if item['group'] not in allowed or not item.get('success') or item['split']=='test' and not a.include_test:continue
 group=item['group'];assert group not in seen;seen[group]=item['split'];s=Path(item['session']);m=json.loads((s/'manifest.json').read_text());split=m['split'];imdir=out/'images'/split;ldir=out/'labels'/split;imdir.mkdir(parents=True,exist_ok=True);ldir.mkdir(parents=True,exist_ok=True);preview=out/'previews';preview.mkdir(exist_ok=True)
 for f in sorted((s/'selected').glob('view_*.npz')):
  data=np.load(f);image=data['rgb'];depth=data['depth'];k=data['k'];camera=data['transform'];truth=json.loads(f.with_suffix('.truth.json').read_text());entities=truth['truth'];robot=entities['mobile_manipulator'];rb=rotation(robot['orientation']);tb=np.array([robot['position'].get(k,0.) for k in 'xyz']);rc=rb@camera[:3,:3];tc=tb+rb@camera[:3,3];h,w=depth.shape;yy,xx=np.indices((h,w));rays=np.column_stack(((xx.ravel()-k[2])/k[0],(yy.ravel()-k[5])/k[4],np.ones(h*w)));annotations=[];quality=[];labels=[];pre=image.copy()
  for obj in m['objects']:
   name=obj['name'];assert name in entities,'Missing truth '+name;po=entities[name];ro=rotation(po['orientation']);to=np.array([po['position'].get(k,0.) for k in 'xyz']);dirs=rays@rc.T@ro;origin=(tc-to)@ro;expected=render_depth(dirs,origin,obj['class'],obj['dimensions']).reshape(h,w);projected=np.isfinite(expected);mask=projected&np.isfinite(depth)&(abs(expected-depth)<.008);vy,vx=np.nonzero(mask);fraction=float(mask.sum()/max(1,projected.sum()));q={'class':obj['class'],'projected_pixels':int(projected.sum()),'visible_pixels':len(vx),'visible_fraction':fraction,'label':False}
   if len(vx):
    vd=depth[vy,vx].astype(float);points=np.column_stack(((vx-k[2])*vd/k[0],(vy-k[5])*vd/k[4],vd))@camera[:3,:3].T+camera[:3,3];q['visible_vertical_span_m']=float(np.ptp(np.percentile(points[:,2],[2,98])));q['minimum_localizer_span_m']=(.4 if obj['class']=='blue_box' else .3)*obj['dimensions'][-1];q['necessary_vertical_span_met']=q['visible_vertical_span_m']>q['minimum_localizer_span_m']
   if len(vx)>=40 and fraction>=.05 and np.ptp(vx)>=3 and np.ptp(vy)>=3:
    x0,y0,x1,y1=map(float,[vx.min(),vy.min(),vx.max()+1,vy.max()+1]);q['label']=True;pos=rb.T@(to-tb);annotations.append({'class':obj['class'],'bbox_xyxy':[x0,y0,x1,y1],'position_base':pos.tolist(),'position_world':to.tolist(),'orientation_world':po['orientation'],'visible_pixels':len(vx),'projected_pixels':int(projected.sum()),'visible_fraction':fraction,'touches_border':bool(x0<=1 or y0<=1 or x1>=w-1 or y1>=h-1)});labels.append(f'{classes.index(obj["class"])} {(x0+x1)/2/w:.8f} {(y0+y1)/2/h:.8f} {(x1-x0)/w:.8f} {(y1-y0)/h:.8f}');cv2.rectangle(pre,(int(x0),int(y0)),(int(x1),int(y1)),(0,255,255),1);cv2.putText(pre,obj['class'],(int(x0),max(15,int(y0)-3)),0,.35,(0,255,255),1)
   quality.append(q)
  name=f'g{group}_{f.stem}';cv2.imwrite(str(imdir/(name+'.png')),image);(ldir/(name+'.txt')).write_text('\n'.join(labels)+'\n');cv2.imwrite(str(preview/(name+'.png')),pre);records.append({'name':name,'arrangement':group,'split':split,'capture':str(f),'capture_sha256':hashlib.sha256(f.read_bytes()).hexdigest(),'image_sha256':hashlib.sha256((imdir/(name+'.png')).read_bytes()).hexdigest(),'frame_meta':str(f.with_suffix('.json')),'annotations':annotations,'quality':quality,'family':m['family'],'configuration_sha256':m['configuration_sha256'],'annotation_policy':'visible depth-matched analytic CAD silhouette; 8mm depth agreement, >=40px and >=5% projected silhouette; no colour masks','sensor':'actual wrist RGB-D'})
if a.include_legacy_train: raise ValueError('Legacy classes incompatible with this new two-class dataset')
if False:
 import shutil
 for old in json.loads((R/'datasets/perception_stage2/records.json').read_text()):
  if old['split']!='train':continue
  name='legacy_'+old['name'];dst=out/'images/train';dst.mkdir(parents=True,exist_ok=True);ld=out/'labels/train';ld.mkdir(parents=True,exist_ok=True);shutil.copy2(R/'datasets/perception_stage2/images/train'/(old['name']+'.png'),dst/(name+'.png'));shutil.copy2(R/'datasets/perception_stage2/labels/train'/(old['name']+'.txt'),ld/(name+'.txt'));records.append({**old,'name':name,'legacy_training_only':True,'image_sha256':hashlib.sha256((dst/(name+'.png')).read_bytes()).hexdigest()})
for split in ['train','val','test']:(out/(split+'.txt')).write_text(''.join(str(out/'images'/split/(r['name']+'.png'))+'\n' for r in records if r['split']==split))
(out/'data.yaml').write_text(yaml.safe_dump({'path':str(out),'train':'train.txt','val':'val.txt','test':'test.txt','names':dict(enumerate(classes))}));(out/'records.json').write_text(json.dumps(records,indent=2)+'\n');summary={'images':len(records),'by_split':{k:sum(r['split']==k for r in records) for k in ['train','val','test']},'groups':{k:sorted({r['arrangement'] for r in records if r['split']==k}) for k in ['train','val','test']},'labels':{c:sum(a['class']==c for r in records for a in r['annotations']) for c in classes},'empty_label_images':sum(not r['annotations'] for r in records),'unique_images':len({r['image_sha256'] for r in records}),'old_data_used':'only original training groups 0..3' if a.include_legacy_train else False};hash_splits={}
for r in records:hash_splits.setdefault(r['image_sha256'],set()).add(r['split'])
assert all(len(v)==1 for v in hash_splits.values()),'Cross-split duplicate images: stop for leakage review'
summary['cross_split_image_duplicates']=0;summary['within_split_repeated_rgb_images']=len(records)-summary['unique_images'];(out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps(summary,indent=2))
