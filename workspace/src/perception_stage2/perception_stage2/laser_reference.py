"""Known static visual box cross-sections for GPU-lidar measurement registration.
Not collision geometry or simulator truth. Dynamic models are never read as map
features; returned provenance identifies every included declared static visual.
"""
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation

def static_visual_segments(world_file,height=.352):
 root=ET.parse(world_file).getroot();segments=[];provenance=[]
 def pose(element):
  if element is None:return np.eye(4)
  if element.get('relative_to'):raise ValueError('Static laser reference relative_to frame unsupported')
  values=list(map(float,(element.text or '').split()))
  if len(values)!=6:raise ValueError('Static laser reference needs declared six-value pose')
  result=np.eye(4);result[:3,:3]=Rotation.from_euler('xyz',values[3:]).as_matrix();result[:3,3]=values[:3];return result
 for model in root.findall('.//world/model'):
  name=model.get('name','')
  if not(name.startswith(('kitchen_','wall_')) or name in ('pick_table','place_table')):continue
  if model.findtext('static','false').lower()!='true':continue
  for link in model.findall('link'):
   for visual in link.findall('visual'):
    size=visual.findtext('geometry/box/size')
    if not size:continue
    sx,sy,sz=map(float,size.split());T=pose(model.find('pose'))@pose(link.find('pose'))@pose(visual.find('pose'));center=T[:3,3]
    if np.max(abs(T[:2,2]))>1e-6:raise ValueError('Tilted static visual needs an explicit laser-plane intersection')
    if not center[2]-sz/2<=height<=center[2]+sz/2:continue
    points=np.array([[-sx/2,-sy/2,0],[sx/2,-sy/2,0],[sx/2,sy/2,0],[-sx/2,sy/2,0]])@T[:3,:3].T+center
    for i in range(4):segments.append([points[i,:2],points[(i+1)%4,:2]]);provenance.append('/'.join([model.get('name'),link.get('name'),visual.get('name')]))
 if not segments:raise ValueError('No declared static visual laser reference')
 return np.asarray(segments),provenance
