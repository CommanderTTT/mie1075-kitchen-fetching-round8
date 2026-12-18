#!/usr/bin/env python3
"""Idle-only independent RGB geometry throughput scaling; no ROS/Gazebo launch."""
import os
os.environ.setdefault('OPENBLAS_NUM_THREADS','1');os.environ.setdefault('OMP_NUM_THREADS','1')
from pathlib import Path
import argparse,json,time,concurrent.futures
import numpy as np
from evaluate_v2_fixed_camera import fit

def main():
 p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--worker-counts',type=int,nargs='+',default=[1,2,4]);a=p.parse_args();assert not a.output.exists();a.output.mkdir(parents=True)
 import psutil
 assert not any(q.info['name'] in ['ruby','move_group','orchestrator_node'] and q.info['status']!='zombie' for q in psutil.process_iter(['name','status'])),'Do not compete with active physical tests'
 source=json.load(open('log/stage4/v2_validation_20261027/fixed_camera_failure_diagnostic/result.json'));tasks=[]
 for case in sorted({x['case'] for x in source['frames']}):
  candidates=sorted([x for x in source['frames'] if x['case']==case and x['fit'].get('valid')],key=lambda x:-x['fit']['elapsed_ms']);tasks.extend({'image':x['image']} for x in candidates[:2])
 records=[];reference=None
 for workers in a.worker_counts:
  assert 1<=workers<=8
  elapsed=[]
  for rep in range(2):
   begin=time.perf_counter()
   with concurrent.futures.ProcessPoolExecutor(max_workers=workers) as pool:results=list(pool.map(fit,tasks))
   elapsed.append(time.perf_counter()-begin);positions=np.array([x['fit']['position_world'] for x in results]);reference=positions if reference is None else reference
   assert np.max(abs(positions-reference))<1e-9,'Parallel numerical outputs diverged'
  records.append({'workers':workers,'blas_threads_per_worker':1,'jobs':len(tasks),'wall_seconds_repetitions':elapsed,'mean_jobs_per_second':len(tasks)/float(np.mean(elapsed))});(a.output/'partial.json').write_text(json.dumps(records,indent=2)+'\n')
 (a.output/'result.json').write_text(json.dumps({'workload':'same8 diagnostic images,3 deterministic optimizer seeds each; repeated only to benchmark CPU scheduling, not new evaluation samples','results':records,'selected_idle_offline_workers':max(records,key=lambda x:x['mean_jobs_per_second'])['workers'],'runtime_robot_observer_or_control_changed':False},indent=2)+'\n');print(records)
if __name__=='__main__':main()
