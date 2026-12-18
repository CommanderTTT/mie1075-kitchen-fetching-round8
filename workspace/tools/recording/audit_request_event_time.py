#!/usr/bin/env python3
"""Supplement, never overwrite the frozen audit: compare frame times with SEND event.
The frozen audit counted from observer-reception ROS time, which can exclude an
already-published response. Numeric nonce is the unchanged C++ start_.nanoseconds().
No robot commands or verifier edits. Explicit source/artifact proof and negative cases.
"""
import json,re,hashlib,subprocess,math
from pathlib import Path
r=Path.cwd();state=json.load(open('log/rc4_recording/current.json'));d=Path(state['docs']);freeze=json.load(open(r/'docs/verification/three_object_closeout/20261028_150049/FINAL_IMPLEMENTATION.json'));source='src/pick_place_orchestrator/src/behavior_tree_nodes/perception_acquire.cpp';text=(r/source).read_bytes();frozen_source=subprocess.check_output(['git','show','95aae57:'+source]);assert text==frozen_source
assert b'request_id_=std::to_string(start_.nanoseconds())' in text and b'start_=node_->now();' in text
for name,digest in freeze['runtime_files'].items():assert hashlib.sha256(Path(name).read_bytes()).hexdigest()==digest,'Runtime differs from frozen artifact'
def stamp(v):return v['sec']+v['nanosec']*1e-9
def candidates(rows,nonce,cls,route,begin,end):
 return {stamp(v['observation_stamp']):v for v in rows if v.get('request_id')==nonce and v.get('requested_class')==cls and v.get('detected_class')==cls and v.get('detector_route')==route and v.get('success') and v.get('status')=='OK' and v.get('candidate_count')==1 and v.get('kitchen_scene_ready') and .65<=float(v.get('confidence',-1))<=1 and begin<=stamp(v['observation_stamp'])<=end}
# Negative tests retain three DISTINCT post-request stamps and exact nonce/class/route.
base={'request_id':'100000000000_tea_box_baseline','requested_class':'tea_box','detected_class':'tea_box','detector_route':'baseline','success':True,'status':'OK','candidate_count':1,'confidence':.9,'kitchen_scene_ready':True}
def item(t):return dict(base,observation_stamp={'sec':int(t),'nanosec':round((t-int(t))*1e9)})
good=[item(100.1),item(100.2),item(100.3)];nonce=base['request_id'];count=lambda rows:len(candidates(rows,nonce,'tea_box','baseline',100.,100.3));tests={'three_distinct_accepts':count(good)==3,'only_two_rejects':count(good[:2])<3,'duplicates_reject':count([good[0]]*3)<3,'pre_request_reject':count([item(99.8),item(99.9),good[0]])<3,'wrong_nonce_reject':count([dict(x,request_id='other') for x in good])<3,'wrong_class_reject':count([dict(x,detected_class='salt_jar') for x in good])<3,'invalid_depth_geometry_reject':count([dict(x,success=False,status='INVALID_GEOMETRY_OR_DEPTH') for x in good])<3,'future_frame_excluded':count([item(100.4)]*3)<3};assert all(tests.values())
for identifier in ['D02_mustard_B','D03_salt_A','D04_tea_B']:
 t=next(x for x in json.load(open(d/'trials.json')) if x['id']==identifier);s=Path(t['session']);rows=json.load(open(s/'perception.json'));requests=[]
 for v in json.load(open(s/'target_requests.json')):
  try:q=json.loads(v['requested_class']);q['observer_receipt_sim']=v['sim'];requests.append(q)
  except (ValueError,TypeError):pass
 original=json.load(open(d/identifier/'perception_use_audit.json'));assert original['checks']['every_accepted_pose_has_matching_fresh_request'];evidence=[]
 for accepted in json.load(open(s/'accepted_targets.json')):
  end=stamp(accepted['header']['stamp']);matches=[v for v in rows if v.get('observation_stamp')==accepted['header']['stamp'] and v.get('success') and v.get('candidate_count')==1];assert matches
  v=matches[0];q=next(q for q in requests if q.get('request_id')==v['request_id'] and q.get('class')==v['requested_class'] and q.get('route')==v['detector_route']);m=re.fullmatch(r'(\d+)_(mustard_bottle|salt_jar|tea_box)_(baseline|yolo11)',q['request_id']);assert m and m[2]==q['class'] and m[3]==q['route'];begin=int(m[1])/1e9;assert begin<=q['observer_receipt_sim'];valid=candidates(rows,q['request_id'],q['class'],q['route'],begin,end);assert len(valid)>=3 and end in valid
  points=[valid[k]['position'] for k in sorted(valid)];xy=max(math.hypot(a[0]-b[0],a[1]-b[1]) for a,b in zip(points,points[1:]));z=max(abs(a[2]-b[2]) for a,b in zip(points,points[1:]));assert xy<=.02 and z<=.02
  evidence.append({'request_id':q['request_id'],'send_event_sim_from_frozen_cpp_nonce':begin,'observer_request_reception_sim':q['observer_receipt_sim'],'accepted_frame_sim':end,'valid_distinct_frame_stamps':sorted(valid),'count_since_send':len(valid),'count_since_observer_receipt':sum(k>=q['observer_receipt_sim'] for k in valid),'maximum_adjacent_xy_displacement_m':xy,'maximum_adjacent_z_displacement_m':z})
 result={'passed':True,'trial':identifier,'original_audit_passed':original['passed'],'original_audit_preserved':True,'scope':'Offline recording-evidence timebase supplement, not a change to runtime or frozen physical acceptance. Send time proven by exact frozen C++ nonce construction and identical runtime hashes. Observer receipt is not request send time.','cpp_source':source,'cpp_source_sha256':hashlib.sha256(text).hexdigest(),'frozen_runtime_files_matched':len(freeze['runtime_files']),'negative_tests':tests,'accepted':evidence};(d/identifier/'perception_event_time_supplement.json').write_text(json.dumps(result,indent=2)+'\n');print(identifier,'send-time audit PASS','original audit',original['passed'],[(e['count_since_send'],e['count_since_observer_receipt']) for e in evidence])
