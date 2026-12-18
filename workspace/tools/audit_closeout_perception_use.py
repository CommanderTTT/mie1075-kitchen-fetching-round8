#!/usr/bin/env python3
"""Correlate actual C++ accepted poses to fresh requested RGB-D instance results."""
import argparse,json,os,pathlib,numpy as np
R=pathlib.Path(__file__).resolve().parents[1];p=argparse.ArgumentParser();p.add_argument('--id',required=True);a=p.parse_args();D=pathlib.Path(os.environ['THREE_OBJECT_EVIDENCE_ROOT']);t=next(v for v in json.load(open(D/'trials.json')) if v['id']==a.id);s=pathlib.Path(t['session']);rows=json.load(open(s/'perception.json'));queries=[]
for v in json.load(open(s/'target_requests.json')):
 try:
  q=json.loads(v['requested_class'])
  if q.get('request_id'):queries.append(dict(q,issued_sim=v['sim']))
 except (ValueError,TypeError,AttributeError):pass
sec=lambda stamp:stamp['sec']+stamp['nanosec']*1e-9
receipts=json.load(open(s/'accepted_target_receptions.json')) if (s/'accepted_target_receptions.json').exists() else [];accepted=[]
for pose in json.load(open(s/'accepted_targets.json')):
 stamp=sec(pose['header']['stamp']);matches=[r for r in rows if r.get('success') and r.get('status')=='OK' and r.get('candidate_count')==1 and r.get('observation_stamp')==pose['header']['stamp']];matched=None
 for r in matches:
  q=next((q for q in queries if q['request_id']==r.get('request_id') and q['class']==r.get('requested_class') and q['route']==r.get('detector_route')),None)
  if q and stamp>=q['issued_sim']:matched=(r,q);break
 if matched:
  r,q=matched;prior=[x for x in rows if x.get('request_id')==q['request_id'] and x.get('success') and x.get('candidate_count')==1 and q['issued_sim']<=sec(x.get('observation_stamp',{'sec':0,'nanosec':0}))<=stamp];count=len({sec(x['observation_stamp']) for x in prior});receipt=next((v for v in receipts if v['observation_stamp']==pose['header']['stamp']),None);age=receipt['sim']-stamp if receipt else None;accepted.append({'observation_sim':stamp,'request_id':q['request_id'],'request_sim':q['issued_sim'],'route':q['route'],'distinct_valid_frames_since_request':count,'raw_components':r.get('raw_candidate_count',len(r.get('detections',[]))),'physical_instances':r['candidate_count'],'component_associations':r.get('component_associations',[]),'observer_reception_age_sim':age,'body_pose':r.get('position'),'matched':True})
 else:accepted.append({'observation_sim':stamp,'matched':False})
checks={'accepted_poses_present':bool(accepted),'every_accepted_pose_has_matching_fresh_request':all(v['matched'] for v in accepted),'three_distinct_consistent_frames':all(v.get('distinct_valid_frames_since_request',0)>=3 for v in accepted)};result={'trial':a.id,'passed':all(checks.values()),'checks':checks,'accepted':accepted,'corrected_raw2_instance1_consumed':any(v.get('raw_components')==2 and v.get('physical_instances')==1 and v.get('component_associations') for v in accepted),'age_limit_scope':'C++ unchanged gate enforces observation age0..0.5s andstamp>=request. Observer reception age is separate, unavailable in earlier logging; not fabricated from publish time.','raw_session':str(s)};out=D/a.id;out.mkdir(exist_ok=True);(out/'perception_use_audit.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2));raise SystemExit(not result['passed'])
