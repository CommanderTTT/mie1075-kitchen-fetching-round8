#!/usr/bin/env python3
"""Collect selected existing evidence; refuse to overwrite differing raw evidence."""
from pathlib import Path
import json,csv,hashlib,shutil,math,argparse
import cv2,numpy as np
ROOT=Path(__file__).resolve().parents[1];base=ROOT/'docs/verification/stage4';ledger=json.load(open(base/'trial_ledger.json'))
p=argparse.ArgumentParser();p.add_argument('--trial-id',action='append');args=p.parse_args()
def preserve(source,dest):
 if not source.exists() or not source.stat().st_size:return
 if dest.exists():
  if hashlib.sha256(source.read_bytes()).digest()!=hashlib.sha256(dest.read_bytes()).digest():raise RuntimeError('Refusing evidence overwrite: '+str(dest))
 else:shutil.copy2(source,dest)
processed=0
for i,row in enumerate(ledger,1):
 if args.trial_id and row['trial_id'] not in args.trial_id:continue
 if row['classification']=='running':continue
 processed+=1
 s=Path(row['session']);folder=Path(row['folder']);out=base/'trials'/row['trial_id'];out.mkdir(parents=True,exist_ok=True);result_path=Path(row.get('analysis_result',folder/'result.json'))
 for name in ['result.json','result_physical.json','result_nonfinger_contacts.json','event_timeline.json']:
  preserve(result_path.parent/name,out/name)
 for name in ['configuration.json']:preserve(folder/name,out/name)
 for name in ['source_snapshot.json','result.json','shutdown_signals.json','renderer.log']:preserve(s/name,out/('runtime_'+name))
 alignment=folder/'alignment'
 if not alignment.exists():alignment=ROOT/f'log/stage4/recovered_analysis_20261026/pilot{i}/alignment'
 preserve(alignment/'alignment_phases.json',out/'alignment_phases.json')
 f=alignment/'alignment_timeseries.csv'
 if f.exists() and not (out/'alignment_sampled.csv').exists():
  rows=list(csv.DictReader(f.open()));fields=['sim','step','tilt_deg','relative_axis_error_deg','relative_x','relative_y','relative_z','finger_center','model_lateral_error','gap','bottom']
  with (out/'alignment_sampled.csv').open('w') as stream:
   w=csv.DictWriter(stream,fieldnames=fields,lineterminator='\n');w.writeheader();w.writerows({k:x[k] for k in fields} for x in rows[::5])
 # Choose a decodable observation-camera image; preserve corrupt tail files.
 images=sorted((s/'delivery_images').glob('*.png'),key=lambda p:float(p.stem));bad=[];chosen=None
 for image in reversed(images):
  if image.stat().st_size and cv2.imread(str(image)) is not None:chosen=image;break
  bad.append({'path':str(image),'size':image.stat().st_size})
 image_record={'invalid_tail_images_preserved':bad,'selected':None}
 if chosen:
  preserve(chosen,out/'last_valid_delivery.png');clock=np.array(json.load(open(s/'clock.json')));outcome=json.load(open(s/'outcome.json'));wall=float(chosen.stem);sim=float(np.interp(wall,clock[:,0],clock[:,1]));within=bool(clock[0,0]<=wall<=clock[-1,0])
  image_record['selected']={'source':str(chosen),'saved':str(out/'last_valid_delivery.png'),'wall':wall,'sim':sim,'sim_seconds_after_action_finish':sim-outcome['finished_sim'],'image_decodes':True,'image_receive_wall_within_recorded_clock':within,'exact_image_sim_stamp_recorded':False,'interpolated_sim_is_clamped_estimate':not within,'note':'Observation camera image, not GUI screenshot. Filename records receive-wall time; interpolated simulation time is approximate and may clamp at last clock. Physics stability is certified independently from pose/contact timeline, not image timing.'}
 (out/'image_integrity.json').write_text(json.dumps(image_record,indent=2)+'\n')
 files={str(f.relative_to(out)):{'sha256':hashlib.sha256(f.read_bytes()).hexdigest(),'bytes':f.stat().st_size} for f in out.iterdir() if f.is_file() and f.name!='evidence_manifest.json'}
 (out/'evidence_manifest.json').write_text(json.dumps({'trial_id':row['trial_id'],'source_session':str(s.relative_to(ROOT)),'analysis_result':str(result_path.relative_to(ROOT)),'files':files},indent=2)+'\n')
print('Preserved selected evidence for',processed,'selected completed trials')
