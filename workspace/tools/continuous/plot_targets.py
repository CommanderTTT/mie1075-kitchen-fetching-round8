#!/usr/bin/env python3
"""Read-only geometry annotation of the CURRENT numeric destination manifest."""
import json,yaml,hashlib,argparse
from pathlib import Path
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
R=Path(__file__).resolve().parents[2];p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
c=yaml.safe_load((R/'config/continuous_delivery_targets.yaml').read_text());scene=json.loads((R/'src/mobile_manipulator_gazebo/config/kitchen_scene.json').read_text());fig,ax=plt.subplots(figsize=(10,9))
for b in scene['boxes']:
 if b['center'][2]-b['size'][2]/2>.94 or b['center'][2]+b['size'][2]/2<.88:continue
 x,y,_=b['center'];sx,sy,_=b['size'];ax.add_patch(plt.Rectangle((x-sx/2,y-sy/2),sx,sy,color='gray',alpha=.3))
ax.add_patch(plt.Rectangle((7.18,.875),.69,1.05,color='black',alpha=.6));ax.text(7,1.4,'STOVE FRONT\nfaces west',ha='right');ax.annotate('Aisle viewer faces EAST',xy=(7.1,1.4),xytext=(5.1,1.4),arrowprops={'arrowstyle':'->'})
for k,t in c['targets'].items():
 if k=='existing_red_container':continue
 x,y,z=t['bottom_center_m'];ax.plot(x,y,'o');ax.annotate(k+'\n'+str([x,y,z]),(x,y),xytext=(5.2,y+.3),arrowprops={'arrowstyle':'->'});dx,dy,heading=t['docking_candidates_xyz_yaw'][t.get('selected_docking_index',0)];ax.plot(dx,dy,'x');ax.text(dx,dy-.18,'dock '+str([dx,dy,heading]),fontsize=8)
ax.set(xlim=(5,8.2),ylim=(-.5,3.6),xlabel='map X (m)',ylabel='map Y (m)',title='Fixed v3 targets: LEFT=+Y / RIGHT=-Y, from service aisle');ax.set_aspect('equal');fig.tight_layout();f=a.output/'stove_left_right_v3.png';assert not f.exists();fig.savefig(f,dpi=150)
manifest={'configuration':c,'configuration_sha256':hashlib.sha256((R/'config/continuous_delivery_targets.yaml').read_bytes()).hexdigest(),'plot':str(f),'source':'actual kitchen collision dimensions; no runtime Gazebo target inputs'};dest=a.output/'destination_manifest_v3.json';assert not dest.exists();dest.write_text(json.dumps(manifest,indent=2));print(f)
