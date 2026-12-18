#!/usr/bin/env python3
"""Actual ROS wrist-sensor observation outcomes; no simulated pose as inference."""
import argparse,collections,json,os,pathlib,sys
R=pathlib.Path(__file__).resolve().parents[1];p=argparse.ArgumentParser();p.add_argument('--id',required=True);p.add_argument('--expected',choices=['present','absent','multiple','distractor','distractor_separate'],required=True);a=p.parse_args();D=pathlib.Path(os.environ['THREE_OBJECT_EVIDENCE_ROOT']);t=next(v for v in json.load(open(D/'trials.json')) if v['id']==a.id);s=pathlib.Path(t['session']);rows=json.load(open(s/'perception.json'));requests=json.load(open(s/'target_requests.json'));queries=[]
for q in requests:
 try:
  v=json.loads(q['requested_class'])
  if v.get('request_id') and '_observation_' in v['request_id']:queries.append(dict(v,issued_sim=q['sim']))
 except (ValueError,TypeError,AttributeError):pass
sec=lambda r:r.get('observation_stamp',{}).get('sec',0)+r.get('observation_stamp',{}).get('nanosec',0)*1e-9
summary={}
for q in queries:
 matched=[r for r in rows if r.get('request_id')==q['request_id'] and r.get('requested_class')==q['class'] and r.get('detector_route')==q['route'] and sec(r)>=q['issued_sim']];good=[r for r in matched if r.get('success') and r.get('status')=='OK' and r.get('candidate_count')==1 and r.get('confidence',0)>=.65];summary[q['class']]={'query':q,'matched_frames':len(matched),'valid_unique_stamps':len({sec(r) for r in good}),'scene_ready_valid':sum(r.get('kitchen_scene_ready',False) for r in good),'raw2_associated1':sum(bool(r.get('raw_candidate_count')==2 and r.get('component_associations')) for r in good),'ambiguous_frames':sum(r.get('status')=='AMBIGUOUS_TARGET' and r.get('candidate_count',0)>=2 for r in matched),'statuses':dict(collections.Counter(r.get('status') for r in matched))}
checks={'startup_passed':(t.get('outcome') or {}).get('result',{}).get('passed',False),'no_mission_goal':not(t.get('outcome') or {}).get('goal_sent',False),'all3explicit_request_ids':set(summary)=={'mustard_bottle','salt_jar','tea_box'},'no_execution_trajectories':not json.load(open(s/'execution_trajectories.json'))}
bottle=summary.get('mustard_bottle',{})
if a.expected=='present':checks.update(mustard_fresh_unique_scene_ready=bottle.get('valid_unique_stamps',0)>=3 and bottle.get('scene_ready_valid',0)>=3,actual_split_components_associated=bottle.get('raw2_associated1',0)>=3,other_classes_valid=all(summary.get(c,{}).get('valid_unique_stamps',0)>=3 for c in ['salt_jar','tea_box']))
elif a.expected=='absent':checks.update(absent_no_valid=bottle.get('valid_unique_stamps',-1)==0,absent_observed_rejections=bottle.get('matched_frames',0)>=3)
elif a.expected=='multiple':checks.update(two_instances_no_valid=bottle.get('valid_unique_stamps',-1)==0,genuine_ambiguity_exercised=bottle.get('ambiguous_frames',0)>=3)
else:
 matched=[r for r in rows if r.get('requested_class')=='mustard_bottle' and r.get('request_id')==bottle.get('query',{}).get('request_id')]
 checks.update(distractor_not_absorbed=bottle.get('valid_unique_stamps',-1)==0)
 if a.expected=='distractor':checks['unexplained_component_preserved']=sum(bool(r.get('unexplained_component_indices') and r.get('component_associations') and r.get('status')=='AMBIGUOUS_TARGET') for r in matched)>=3
 else:checks['independent_unknown_region_not_merged']=sum(bool(r.get('unexplained_component_indices') and any(c['body_geometry_valid'] for c in r.get('component_provenance',[])) and r.get('status')=='AMBIGUOUS_TARGET') for r in matched)>=3
result={'trial':a.id,'source_commit':t['source_commit'],'expected':a.expected,'checks':checks,'passed':all(checks.values()),'queries':summary,'all_results_status_counts':dict(collections.Counter(r.get('status') for r in rows)),'raw_session':str(s),'scope':'Actual ROS/Gazebo wrist RGB-D, explicit request association and observed geometry only; no robot mission/motion requested; all early invalid/pre-request observations retained.'};out=D/a.id;out.mkdir(exist_ok=True);(out/'observation_verification.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2));sys.exit(not result['passed'])
