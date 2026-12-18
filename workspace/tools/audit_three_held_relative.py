#!/usr/bin/env python3
import os
"""Ground-truth independent evaluation of full relative motion, never runtime."""
import argparse,json,subprocess,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
R=Path(__file__).resolve().parents[1];D=Path(os.environ.get('THREE_OBJECT_EVIDENCE_ROOT',str(R/'docs/verification/three_object_completion_20261028'))).resolve();p=argparse.ArgumentParser();p.add_argument('--id',required=True);a=p.parse_args();subprocess.run([sys.executable,str(R/'tools/audit_short_held_model.py'),'--id',a.id,'--evidence-root',str(D)],check=True,stdout=subprocess.DEVNULL);f=D/a.id;x=json.load(open(f/'held_model_audit.json'));rows=x['samples'];result={'trial':a.id,'samples':len(rows),'policy':'GT independent diagnostics only, no runtime control; initial held sample reference, not guaranteed rigid attachment; exact BOX is used by planner, old radial metric is conservative enclosing-cylinder diagnostic only'}
if rows:
 q0=Rotation.from_quat(rows[0]['relative_quaternion_xyzw']);p0=np.array(rows[0]['relative_xyz']);relative=[]
 for row in rows:
  relative.append({'sim':row['sim'],'centre_change_m':float(np.linalg.norm(np.array(row['relative_xyz'])-p0)),'relative_rotation_deg':float(np.degrees((q0.inv()*Rotation.from_quat(row['relative_quaternion_xyzw'])).magnitude())),'world_tilt_deg':row['object_world_tilt_deg']})
 result.update(initial_relative_pose=rows[0],max_relative_rotation_deg=max(r['relative_rotation_deg'] for r in relative),max_centre_change_m=max(r['centre_change_m'] for r in relative),max_world_tilt_deg=max(r['world_tilt_deg'] for r in relative),timeseries=relative)
(f/'relative_transform_diagnostics.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({k:v for k,v in result.items() if k!='timeseries'},indent=2))
