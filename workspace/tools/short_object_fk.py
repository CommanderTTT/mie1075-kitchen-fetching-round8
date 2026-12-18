"""Project URDF FK and collision-vertex audit; no robot commands."""
import itertools,struct,re
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from ament_index_python.packages import get_package_share_directory

def origin(e):
 t=np.eye(4)
 if e is not None:t[:3,3]=list(map(float,e.get('xyz','0 0 0').split()));t[:3,:3]=Rotation.from_euler('xyz',list(map(float,e.get('rpy','0 0 0').split()))).as_matrix()
 return t

def transforms(robot,q):
 links={e.get('name') for e in robot.findall('link')};children={j.find('child').get('link') for j in robot.findall('joint')};out={next(iter(links-children)):np.eye(4)};pending=list(robot.findall('joint'))
 while pending:
  remaining=[]
  for j in pending:
   parent=j.find('parent').get('link')
   if parent not in out:remaining.append(j);continue
   t=origin(j.find('origin'));a=j.find('axis');axis=np.array(list(map(float,a.get('xyz','1 0 0').split()))) if a is not None else np.array([1.,0,0]);v=float(q.get(j.get('name'),0.));motion=np.eye(4)
   if j.get('type') in ['revolute','continuous']:motion[:3,:3]=Rotation.from_rotvec(axis*v).as_matrix()
   elif j.get('type')=='prismatic':motion[:3,3]=axis*v
   out[j.find('child').get('link')]=out[parent]@t@motion
  assert len(remaining)<len(pending),'URDF tree stalled';pending=remaining
 return out

def mesh_vertices(uri):
 if uri.startswith('package://'):
  package,tail=uri[10:].split('/',1);p=Path(get_package_share_directory(package))/tail
 else:p=Path(uri.removeprefix('file://'))
 b=p.read_bytes();n=struct.unpack('<I',b[80:84])[0]
 if len(b)==84+n*50:
  dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attr','<u2')]);return np.frombuffer(b,dtype=dtype,offset=84,count=n)['vertices'].reshape(-1,3).astype(float)
 return np.array([[float(v) for v in m] for m in re.findall(r'vertex\s+([-+.e\d]+)\s+([-+.e\d]+)\s+([-+.e\d]+)',b.decode())])

def arm_bounds(robot,q):
 tf=transforms(robot,q);points=[];bylink={}
 for link in robot.findall('link'):
  name=link.get('name')
  if not(name.startswith('ur5e_') or name in ['finger_left','finger_right','wrist_camera_link']):continue
  lp=[]
  for c in link.findall('collision'):
   g=c.find('geometry');mesh=g.find('mesh');box=g.find('box');cyl=g.find('cylinder');sphere=g.find('sphere')
   if mesh is not None:v=mesh_vertices(mesh.get('filename'))*np.array(list(map(float,mesh.get('scale','1 1 1').split())))
   elif box is not None:v=np.array(list(itertools.product(*[[-x/2,x/2] for x in map(float,box.get('size').split())])))
   elif cyl is not None:v=np.array(list(itertools.product([-float(cyl.get('radius')),float(cyl.get('radius'))],[-float(cyl.get('radius')),float(cyl.get('radius'))],[-float(cyl.get('length'))/2,float(cyl.get('length'))/2])))
   elif sphere is not None:v=np.array(list(itertools.product(*[[-float(sphere.get('radius')),float(sphere.get('radius'))]]*3)))
   else:continue
   t=tf[name]@origin(c.find('origin'));lp.extend((v@t[:3,:3].T+t[:3,3]).tolist())
  if lp:
   p=np.array(lp);points.extend(lp);bylink[name]={'min':p.min(axis=0).tolist(),'max':p.max(axis=0).tolist()}
 p=np.array(points);return {'min':p.min(axis=0).tolist(),'max':p.max(axis=0).tolist(),'links':bylink,'inside_original_xy_footprint':bool(np.all(p[:,0]>=-.495)&np.all(p[:,0]<=.495)&np.all(p[:,1]>=-.34)&np.all(p[:,1]<=.34))}
