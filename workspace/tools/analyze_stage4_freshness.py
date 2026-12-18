#!/usr/bin/env python3
"""Summarize durable no-motion freshness evidence; never treats idle pass as motion qualification."""
import argparse,json,hashlib
from pathlib import Path
import numpy as np
p=argparse.ArgumentParser();p.add_argument('session',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
d=json.loads(next(a.session.glob('freshness_probe_*.json')).read_text());r=json.loads((a.session/'freshness_result.json').read_text())
checks=[x for x in d['trace'] if x['kind']=='check'];callbacks=[x for x in d['trace'] if x['kind']=='callback']
def summary(x):return dict(zip(['min','median','p95','max'],map(float,np.percentile(x,[0,50,95,100])))) if x else None
ages=[v['age_sim']*1000 for x in checks for v in x['joints'].values()]
transport=[(x['dds_received_unix_ns']-x['dds_source_unix_ns'])/1e6 for x in callbacks if x['dds_received_unix_ns'] and x['dds_source_unix_ns']]
queue=[(x['callback_unix_ns']-x['dds_received_unix_ns'])/1e6 for x in callbacks if x['dds_received_unix_ns']]
update=[(x['cache_wall']-x['callback_wall'])*1000 for x in callbacks]
reg=[x for x in callbacks if x['regressions']]
result={'session':str(a.session),'check_count':len(checks),'probe_duration_wall':d['wall_seconds'],'failures':d['failures'],'successful_laser_fits':d['fits'],'cache_age_ms':summary(ages),'sampled_dds_transport_ms':summary(transport),'sampled_dds_reception_to_callback_ms_raw_not_validated':summary(queue),'callback_latency_valid':False,'unix_minus_monotonic_range_seconds':max(x['callback_unix_ns']*1e-9-x['callback_wall'] for x in callbacks)-min(x['callback_unix_ns']*1e-9-x['callback_wall'] for x in callbacks),'negative_unix_latency_samples':sum(x<0 for x in queue),'sampled_callback_to_cache_ms':summary(update),'callback_count':d['counts']['callbacks'],'regressive_callbacks':d['counts']['regressions'],'max_timestamp_regression_ms':1000*max((max(x['regressions'].values()) for x in reg),default=0),'average_rtf':r['average_rtf'],'scene_sample_count':len(r['scene_samples']),'last_validity':r['last_validity'],'missing_arm_names_at_checks':sorted(set(n for n in ['ur5e_'+v+'_joint' for v in ['shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3']] if any(n not in x['joints'] for x in checks))),'qualification':False,'limitation':'No successful laser fit, no actual grasp planning or execution, before-fix fast idle only. Historical 500ms rejection not reproduced.','evidence_sha256':{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in a.session.glob('freshness*')},'selected_regressions':reg[:3],'worst_check':max(checks,key=lambda x:max((v['age_sim'] for v in x['joints'].values()),default=0))}
a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({k:v for k,v in result.items() if k not in ['worst_check','selected_regressions','evidence_sha256']},indent=2))
