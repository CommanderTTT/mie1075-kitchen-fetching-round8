#!/usr/bin/env python3
"""Ground-truth projection labels actual simulation captures; split by arrangement."""
import argparse,json,hashlib
from pathlib import Path
import cv2,numpy as np,yaml
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('--runtime',type=Path,default=ROOT/'log/perception_stage2/runtime');p.add_argument('--output',type=Path,default=ROOT/'datasets/perception_stage2');a=p.parse_args();out=a.output.resolve();assert out.is_relative_to(ROOT);out.mkdir(parents=True,exist_ok=True)
classes=['yellow_cylinder','blue_box','green_cylinder'];records=[];split_groups={k:set() for k in ['train','val','test']}
seen=set()
for session in sorted(a.runtime.glob('session_*'),reverse=True):
 if not (session/'manifest.json').exists() or not (session/'gazebo_truth.json').exists():continue
 try:manifest=json.loads((session/'manifest.json').read_text());truth=json.loads((session/'gazebo_truth.json').read_text())
 except (OSError,json.JSONDecodeError):continue
 if 'pose' not in truth:continue
 poses={p['name']:p for p in truth['pose']};split=manifest['split'];group=manifest['arrangement']
 if split in ['val','test'] and manifest.get('scene_revision')!=2:continue
 first=next(iter((session/'frames').glob('*.json')),None)
 if first is None or json.loads(first.read_text()).get('method')!='baseline' or group in seen:continue
 seen.add(group);split_groups[split].add(group)
 objects=[{'name':'workpiece','class':'yellow_cylinder','dimensions':[.03,.4]}]+manifest['objects'];frames=sorted((session/'frames').glob('*.npz'))
 # Sample spaced frames within each arrangement; never put adjacent frames into different splits.
 for frame in frames[3::max(1,len(frames)//4)][:4]:
  data=np.load(frame);image=data['rgb'];camera=data['transform'];spawn=np.array(manifest['observation_spawn']);h,w=image.shape[:2];k=data['k'];labels=[];annotations=[];preview=image.copy()
  for obj in objects:
   pose=poses[obj['name']];pos=np.array([pose['position'].get(v,0.) for v in ['x','y','z']]);ori=pose['orientation'];rot=Rotation.from_quat([ori.get(v,0.) for v in ['x','y','z','w']]).as_matrix();dims=obj['dimensions']
   if obj['class']=='blue_box':points=np.array([[x,y,z] for x in [-dims[0]/2,dims[0]/2] for y in [-dims[1]/2,dims[1]/2] for z in [-dims[2]/2,dims[2]/2]])
   else:points=np.array([[dims[0]*np.cos(t),dims[0]*np.sin(t),z] for t in np.linspace(0,2*np.pi,64) for z in [-dims[1]/2,dims[1]/2]])
   world=points@rot.T+pos;optical=(world-spawn-camera[:3,3])@camera[:3,:3];front=optical[:,2]>.1
   if not front.all():continue
   u=k[0]*optical[:,0]/optical[:,2]+k[2];v=k[4]*optical[:,1]/optical[:,2]+k[5];x1,x2=np.clip([u.min(),u.max()],0,w-1);y1,y2=np.clip([v.min(),v.max()],0,h-1)
   if x2-x1<4 or y2-y1<4:continue
   labels.append(f'{classes.index(obj["class"])} {(x1+x2)/2/w:.7f} {(y1+y2)/2/h:.7f} {(x2-x1)/w:.7f} {(y2-y1)/h:.7f}')
   annotations.append({'class':obj['class'],'bbox_xyxy':[float(x1),float(y1),float(x2),float(y2)],'ground_truth_world':pos.tolist(),'ground_truth_orientation':ori})
   cv2.rectangle(preview,(int(x1),int(y1)),(int(x2),int(y2)),(0,0,255),1);cv2.putText(preview,obj['class'],(int(x1),max(10,int(y1)-4)),0,.35,(0,0,255),1)
  if len(labels)!=3:continue
  name=f'arr{group}_{frame.stem}';images=out/'images'/split;labeldir=out/'labels'/split;images.mkdir(parents=True,exist_ok=True);labeldir.mkdir(parents=True,exist_ok=True)
  cv2.imwrite(str(images/(name+'.png')),image);(labeldir/(name+'.txt')).write_text('\n'.join(labels)+'\n');(out/'previews').mkdir(exist_ok=True);cv2.imwrite(str(out/'previews'/(name+'.png')),preview)
  records.append({'name':name,'arrangement':group,'split':split,'capture':str(frame.resolve()),'capture_sha256':hashlib.sha256(frame.read_bytes()).hexdigest(),'spawn':spawn.tolist(),'annotations':annotations})
assert not(split_groups['train']&split_groups['test'] or split_groups['train']&split_groups['val'] or split_groups['val']&split_groups['test'])
for split in ['train','val','test']:(out/(split+'.txt')).write_text(''.join(str(out/'images'/split/(r['name']+'.png'))+'\n' for r in records if r['split']==split))
(out/'data.yaml').write_text(yaml.safe_dump({'path':str(out),'train':'train.txt','val':'val.txt','test':'test.txt','names':dict(enumerate(classes))}))
(out/'records.json').write_text(json.dumps(records,indent=2));print(json.dumps({'samples':len(records),'split_groups':{k:sorted(v) for k,v in split_groups.items()},'counts':{k:sum(r['split']==k for r in records) for k in split_groups}},indent=2))
