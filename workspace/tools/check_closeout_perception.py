#!/usr/bin/env python3
"""Saved-frame diagnostic regression plus measured4-worker throughput; no ROS actions."""
import argparse,concurrent.futures,json,os,pathlib,time,sys
os.environ.setdefault('OPENBLAS_NUM_THREADS','1');R=pathlib.Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'src/perception_stage2'))
import numpy as np,cv2
from perception_stage2.core import process,color_candidates

def evaluate(case):
 d=np.load(case['frame']);r=process(d['rgb'],d['depth'],d['k'],d['transform'],case['class']);latency=r.pop('latency_ms');old=case['result'];return {'id':case['id'],'class':case['class'],'group':case['group'],'expected_instances_evaluation_only':case['expected_instances'],'frame':case['frame'],'result':r,'latency_ms':latency,'unchanged_nonbottle':r==old if case['class']!='mustard_bottle' else None}

def main():
 p=argparse.ArgumentParser();p.add_argument('--evidence-root',type=pathlib.Path,required=True);a=p.parse_args();D=a.evidence_root.resolve();reference=json.load(open(D/'perception_reference.json'));start=time.perf_counter()
 with concurrent.futures.ProcessPoolExecutor(max_workers=4) as pool:rows=list(pool.map(evaluate,reference))
 parallel_seconds=time.perf_counter()-start
 assert all(r['unchanged_nonbottle'] for r in rows if r['class']!='mustard_bottle')
 old=R/'docs/verification/three_object_completion_20261028';v=json.load(open(old/'F11_mustard_B_v7/saved_frame_candidate_replay.json'));d=np.load(v['source_frame']);base=process(d['rgb'],d['depth'],d['k'],d['transform'],'mustard_bottle');assert base['success'] and base['candidate_count']==1 and base['raw_candidate_count']==2 and base['position']==v['result']['position']
 candidates=color_candidates(d['rgb'],'mustard_bottle');body=next(x['index'] for x in base['component_provenance'] if x['body_geometry_valid']);cap=base['component_associations'][0]['component_index'];negative={}
 def check(name,image,depth,expected):
  r=process(image,depth,d['k'],d['transform'],'mustard_bottle');assert r['success']==expected,(name,r);negative[name]=r
 check('all_invalid_depth',d['rgb'],np.full_like(d['depth'],np.nan),False)
 check('dimension_mismatched_depth',d['rgb'],d['depth'][:,:-1],False)
 check('spatial_depth_misalignment_40px',d['rgb'],np.roll(d['depth'],40,axis=1),False)
 im=d['rgb'].copy();dep=d['depth'].copy();im[candidates[cap]['mask']>0]=128;dep[candidates[cap]['mask']>0]=np.nan;check('observable_body_cap_not_required',im,dep,True)
 im=d['rgb'].copy();dep=d['depth'].copy();im[candidates[body]['mask']>0]=128;dep[candidates[body]['mask']>0]=np.nan;check('cap_only_no_invented_body',im,dep,False)
 for name,value in [('fragment_invalid_depth',np.nan),('fragment_inconsistent_depth',.25)]:
  dep=d['depth'].copy();dep[candidates[cap]['mask']>0]=value;check(name,d['rgb'],dep,False)
 # Real cap pixels copied to a separate image region: synthetic diagnostic,
 # not an unseen physical scene. Correct depth places it far from this body.
 im=d['rgb'].copy();dep=d['depth'].copy();x,y,w,h=candidates[cap]['bbox'];im[100:100+h,100:100+w]=d['rgb'][y:y+h,x:x+w];dep[100:100+h,100:100+w]=d['depth'][y:y+h,x:x+w];check('similar_colour_unexplained_spatial_distractor',im,dep,False)
 counts={}
 for expected in [0,1,2]:
  selected=[r for r in rows if r['class']=='mustard_bottle' and r['group']=='previously_inspected_diagnostic' and r['expected_instances_evaluation_only']==expected];counts[str(expected)]={'n':len(selected),'successes':sum(r['result']['success'] for r in selected),'strict_single_instance':sum(r['result']['success'] and r['result']['candidate_count']==1 for r in selected)}
 assert counts['0']['successes']==0 and counts['2']['successes']==0
 report={'passed':True,'cases':len(rows),'parallel_workers':4,'parallel_wall_s':parallel_seconds,'serial_latency_sum_s':sum(r['latency_ms'] for r in rows)/1000,'nonbottle_unchanged_cases':sum(r['class']!='mustard_bottle' for r in rows),'mustard_old_diagnostic_counts':counts,'exact_failure_corrected':base,'perturbation_cases':negative,'rows':rows,'integrity':'All are previously inspected diagnostic recordings or explicitly synthetic perturbations; no new independent detection benchmark, no training/labels modified.'};(D/'perception_regression.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps({k:v for k,v in report.items() if k not in ['rows','perturbation_cases','exact_failure_corrected']},indent=2))
if __name__=='__main__':main()
