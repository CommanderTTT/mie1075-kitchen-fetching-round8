#!/usr/bin/env python3
"""A laser-height localization map, separate from conservative navigation map."""
from pathlib import Path
import json,hashlib,math
import numpy as np
ROOT=Path(__file__).resolve().parents[1];folder=ROOT/'src/mobile_manipulator_gazebo/config';scene=json.loads((folder/'kitchen_scene.json').read_text());res=.025;width,height=640,480;image=np.full((height,width),254,np.uint8);included=[];excluded=[]
for b in scene['boxes']:
 x,y,z=b['center'];sx,sy,sz=b['size']
 if not z-sz/2<=.352<=z+sz/2:excluded.append(b['id']);continue
 included.append(b['id']);c0=max(0,math.floor((x-sx/2+8)/res));c1=min(width,math.ceil((x+sx/2+8)/res));r0=max(0,math.floor((6-y-sy/2)/res));r1=min(height,math.ceil((6-y+sy/2)/res));image[r0:r1,c0:c1]=0
pgm=folder/'stage3_localization.pgm';pgm.write_bytes(f'P5\n{width} {height}\n255\n'.encode()+image.tobytes());(folder/'stage3_localization.yaml').write_text('image: stage3_localization.pgm\nmode: trinary\nresolution: 0.025\norigin: [-8.0, -6.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n');(folder/'stage3_localization.json').write_text(json.dumps({'purpose':'AMCL laser-height map only; navigation safety occupancy unchanged','height':.352,'resolution':res,'included':included,'excluded':excluded,'pgm_sha256':hashlib.sha256(pgm.read_bytes()).hexdigest()},indent=2)+'\n');print('included',len(included),'excluded',len(excluded))
