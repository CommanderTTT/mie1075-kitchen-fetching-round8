"""Read an already observed/FK MoveIt attachment, never simulator truth."""
from pathlib import Path
import yaml,numpy as np
from scipy.spatial.transform import Rotation
def saved_attachment(source):
 for file in sorted(Path(source).glob('native_check_*_scene.yaml'),reverse=True):
  scene=yaml.safe_load(file.read_text())
  for item in scene.get('robot_state',{}).get('attached_collision_objects',[]):
   obj=item.get('object',{})
   if obj.get('id')=='target_payload' and obj.get('subframe_names')==['class_origin']:
    assert obj['header']['frame_id']=='ur5e_tool0' and len(obj['primitives'])==1
    return item,str(file)
 raise ValueError('Missing saved observed/FK attachment; refusing nominal cuboid orientation')
def pose_matrix(pose):
 t=np.eye(4);t[:3,3]=[pose['position'][k] for k in 'xyz'];t[:3,:3]=Rotation.from_quat([pose['orientation'][k] for k in ['x','y','z','w']]).as_matrix();return t
