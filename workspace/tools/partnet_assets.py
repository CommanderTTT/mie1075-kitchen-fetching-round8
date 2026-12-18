#!/usr/bin/env python3
"""Authorized, selective PartNet acquisition and full-URDF closed-pose preparation.
No SAPIEN dependency; no credentials printed/persisted. All dataset output ignored.
"""
import argparse,hashlib,json,os,subprocess,urllib.request,urllib.error,urllib.parse,zipfile
from pathlib import Path
import xml.etree.ElementTree as E
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
MANIFEST=ROOT/'assets/partnet/manifest.json'
BASE=ROOT/'external/partnet'
class Redirect(urllib.request.HTTPRedirectHandler):
 def redirect_request(self,req,*args):
  new=super().redirect_request(req,*args)
  if new and urllib.parse.urlparse(new.full_url).netloc!=urllib.parse.urlparse(req.full_url).netloc:new.remove_header('Authorization')
  return new
def get(url):
 token=os.environ.get('HF_TOKEN') or os.environ.get('HUGGING_FACE_HUB_TOKEN')
 if not token:
  for p in [Path.home()/'.cache/huggingface/token',Path.home()/'.huggingface/token']:
   if p.is_file():token=p.read_text().strip();break
 headers={'User-Agent':'MIE1075-authorized-asset-preparation'}
 if token:headers['Authorization']='Bearer '+token
 try:
  with urllib.request.build_opener(Redirect).open(urllib.request.Request(url,headers=headers),timeout=40) as f:return f.read()
 except urllib.error.HTTPError as e:raise SystemExit(f'Official dataset HTTP {e.code}. Obtain approval on the official HF page and authenticate locally; no fallback mirror used.') from None
def data_url(filename):
 m=json.loads(MANIFEST.read_text());return m['source']+'/resolve/'+m['source_revision']+'/'+filename
def catalog():
 raw=get(data_url('metadata.json'));dest=BASE/'catalog';dest.mkdir(parents=True,exist_ok=True);(dest/'metadata.json').write_bytes(raw)
 print('Authorized metadata saved locally. Inspect actual IDs/category/parts before selection; no automatic ID guesses.')
def fetch(model_id):
 assert model_id.isdigit(),'Use an actual ID verified in authorized metadata'
 archive=BASE/'original'/model_id/(model_id+'.zip');assert not archive.exists(),'Original already exists; never overwrite'
 raw=get(data_url(model_id+'.zip'));archive.parent.mkdir(parents=True);archive.write_bytes(raw)
 with zipfile.ZipFile(archive) as z:
  assert sum(x.file_size for x in z.infolist())<1024**3,'Selected model exceeds 1 GiB extraction budget'
  for x in z.infolist():
   p=archive.parent/x.filename
   assert p.resolve().is_relative_to(archive.parent.resolve()) and (x.external_attr>>16)&0o170000!=0o120000,'Unsafe archive member'
  z.extractall(archive.parent)
 (archive.parent/'acquisition.json').write_text(json.dumps({'model_id':model_id,'revision':json.loads(MANIFEST.read_text())['source_revision'],'archive_sha256':hashlib.sha256(raw).hexdigest(),'source':json.loads(MANIFEST.read_text())['source'],'file_sha256':{str(p.relative_to(archive.parent)):hashlib.sha256(p.read_bytes()).hexdigest() for p in archive.parent.rglob('*') if p.is_file()}},indent=2))
 print('Selected original preserved intact:',archive.parent.relative_to(ROOT))
def rotation(rpy):
 r,p,y=rpy;cx,sx=np.cos(r),np.sin(r);cy,sy=np.cos(p),np.sin(p);cz,sz=np.cos(y),np.sin(y)
 return np.array([[cz*cy,cz*sy*sx-sz*cx,cz*sy*cx+sz*sx],[sz*cy,sz*sy*sx+cz*cx,sz*sy*cx-cz*sx],[-sy,cy*sx,cy*cx]])
def rpy(R):
 p=np.arcsin(np.clip(-R[2,0],-1,1))
 if abs(np.cos(p))<1e-8:return [0.,float(p),float(np.arctan2(-R[0,1],R[1,1]))]
 return [float(np.arctan2(R[2,1],R[2,2])),float(p),float(np.arctan2(R[1,0],R[0,0]))]
def freeze(args):
 source=args.urdf.resolve();assert source.is_relative_to((BASE/'original').resolve()),'Original must be in ignored original directory'
 poses=json.loads(args.closed_poses.read_text());tree=E.parse(source);robot=tree.getroot();s=args.scale
 assert s>0
 movable={j.get('name') for j in robot.findall('joint') if j.get('type')!='fixed'}
 assert set(poses)==movable,'Explicit verified CLOSED value required for every movable joint; zero is not assumed'
 for j in robot.findall('joint'):
  origin=j.find('origin')
  if origin is None:origin=E.SubElement(j,'origin',xyz='0 0 0',rpy='0 0 0')
  xyz=np.array(list(map(float,origin.get('xyz','0 0 0').split())));R=rotation(list(map(float,origin.get('rpy','0 0 0').split())))
  if j.get('type')!='fixed':
   q=float(poses[j.get('name')]);axis=j.find('axis');a=np.array(list(map(float,axis.get('xyz','1 0 0').split()))) if axis is not None else np.array([1.,0,0]);a=a/np.linalg.norm(a)
   limit=j.find('limit')
   if limit is not None:
    assert float(limit.get('lower','-inf'))<=q<=float(limit.get('upper','inf')),'Closed pose outside joint limits'
   if j.get('type')=='prismatic':xyz+=R@a*q
   elif j.get('type') in ['revolute','continuous']:
    K=np.array([[0,-a[2],a[1]],[a[2],0,-a[0]],[-a[1],a[0],0]]);R=R@(np.eye(3)+np.sin(q)*K+(1-np.cos(q))*(K@K))
   else:raise ValueError('Unsupported joint type; inspect model rather than dropping parts')
   j.set('type','fixed')
   for child in list(j):
    if child.tag in ['axis','limit','mimic','dynamics']:j.remove(child)
  origin.set('xyz',' '.join(map(str,xyz*s)));origin.set('rpy',' '.join(map(str,rpy(R))))
 for link in robot.findall('link'):
  for c in list(link.findall('collision')):link.remove(c)
  for origin in link.findall('visual/origin'):origin.set('xyz',' '.join(str(float(x)*s) for x in origin.get('xyz','0 0 0').split()))
  for mesh in link.findall('visual/geometry/mesh'):
   filename=mesh.get('filename');assert not filename.startswith(('http:','https:','package:')),'Resolve all model dependencies locally first'
   p=(source.parent/filename.removeprefix('file://')).resolve();assert p.is_file() and p.is_relative_to((BASE/'original').resolve())
   mesh.set('filename',p.as_uri());mesh.set('scale',' '.join(str(float(x)*s) for x in mesh.get('scale','1 1 1').split()))
  for texture in link.findall('visual/material/texture'):
   p=(source.parent/texture.get('filename')).resolve();assert p.is_file();texture.set('filename',p.as_uri())
  for box in link.findall('visual/geometry/box'):box.set('size',' '.join(str(float(x)*s) for x in box.get('size').split()))
  for c in link.findall('visual/geometry/cylinder'):
   for k in ['radius','length']:c.set(k,str(float(c.get(k))*s))
  for sphere in link.findall('visual/geometry/sphere'):sphere.set('radius',str(float(sphere.get('radius'))*s))
 children={j.find('child').get('link') for j in robot.findall('joint')};roots=[l for l in robot.findall('link') if l.get('name') not in children];assert len(roots)==1
 lo=np.array(args.bounds[:3]);hi=np.array(args.bounds[3:]);assert np.all(hi>lo)
 c=E.SubElement(roots[0],'collision',name='lightweight_measured_bounds');E.SubElement(c,'origin',xyz=' '.join(map(str,(lo+hi)/2*s)),rpy='0 0 0');g=E.SubElement(c,'geometry');E.SubElement(g,'box',size=' '.join(map(str,(hi-lo)*s)))
 dest=BASE/'derived'/args.model_id;dest.mkdir(parents=True,exist_ok=False);urdf=dest/'closed.urdf';tree.write(urdf)
 p=subprocess.run(['gz','sdf','-p',str(urdf)],capture_output=True,text=True,check=True);(dest/'model.sdf').write_text(p.stdout)
 model=E.fromstring(p.stdout).find('model')
 static=model.find('static')
 if static is None:static=E.SubElement(model,'static')
 static.text='true'
 assert len(model.findall('.//visual'))==len(robot.findall('link/visual')),'Conversion lost visible parts; do not enable'
 pose=model.find('pose')
 if pose is None:pose=E.SubElement(model,'pose')
 center=(lo+hi)/2*s;world=args.world_floor;pose.text=f'{world[0]-center[0]} {world[1]-center[1]} {world[2]-lo[2]*s} 0 0 0'
 sdf=E.Element('sdf',version='1.8');sdf.append(model);E.ElementTree(sdf).write(dest/'model.sdf')
 (dest/'preparation.json').write_text(json.dumps({'model_id':args.model_id,'source_revision':json.loads(MANIFEST.read_text())['source_revision'],'source_urdf_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),'source_visual_count':len(robot.findall('link/visual')),'converted_visual_count':len(model.findall('.//visual')),'explicit_verified_closed_joint_positions':poses,'measured_source_bounds':args.bounds,'uniform_scale':s,'final_dimensions_m':list((hi-lo)*s),'world_floor_origin':world,'validation_status':'PREPARED_NOT_SCENE_VALIDATED','note':'Measure bounds before calling; inspect all assembled parts/materials/ground contact in Gazebo before enabling enhanced world. No asset is automatically enabled.'},indent=2))
 print('Full-link adaptation prepared under ignored external/partnet/derived; not auto-enabled')
def main():
 p=argparse.ArgumentParser(description=__doc__);sub=p.add_subparsers(dest='command',required=True);sub.add_parser('catalog');f=sub.add_parser('fetch');f.add_argument('--model-id',required=True)
 f=sub.add_parser('freeze');f.add_argument('--model-id',required=True);f.add_argument('--urdf',type=Path,required=True);f.add_argument('--closed-poses',type=Path,required=True);f.add_argument('--scale',type=float,default=1);f.add_argument('--bounds',type=float,nargs=6,required=True);f.add_argument('--world-floor',type=float,nargs=3,required=True)
 args=p.parse_args()
 if hasattr(args,'model_id'):assert args.model_id.isdigit(),'Only verified numeric model IDs are accepted'
 if args.command=='catalog':catalog()
 elif args.command=='fetch':fetch(args.model_id)
 else:freeze(args)
if __name__=='__main__':main()
