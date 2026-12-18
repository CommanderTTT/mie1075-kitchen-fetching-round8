#!/usr/bin/env python3
"""Saved-only stationary startup/shutdown gate before a full mission."""
import argparse,json,re
from pathlib import Path
from stage3_durable_evidence import ROOT,atomic_json
p=argparse.ArgumentParser();p.add_argument('session',type=Path);p.add_argument('--output',required=True,type=Path);a=p.parse_args();folder=a.session.resolve();assert folder.is_relative_to(ROOT)
load=lambda n:json.loads((folder/(n+'.json')).read_text())
events=[json.loads(s) for s in (folder/'process_events.jsonl').read_text().splitlines() if s.strip()];started={x['pid'] for x in events if x['kind']=='start'};exits=[x for x in events if x['kind']=='exit'];exitpids={x['pid'] for x in exits};outcome=load('outcome');result=load('result');text=(folder/'startup.log').read_text(errors='replace');crashes=re.findall(r'[^\n]*(?:Segmentation fault|Bus error|SIGSEGV|SIGBUS|exit code -11|exit code -7)[^\n]*',text)
checks={'stationary_startup_passed':outcome.get('result',{}).get('passed') is True,'mission_never_sent':not outcome['goal_sent'],'gui_visible':load('gui_window').get('viewable') is True,'all_launched_processes_exited':started==exitpids,'no_abnormal_exit':all(x['returncode'] in [0,-2,130] for x in exits),'no_crash_text':not crashes,'no_forced_cleanup':not result['shutdown_escalated'],'no_remaining_owned_processes':not result['remaining_owned_processes'],'no_write_scope_violations':not result['permission_scope_violations'],'observer_exit_zero':result['observer_returncode']==0,'live_checkpoint_written':load('journal_checkpoint')['counts']['joints']>20}
r={'session':str(folder),'checks':checks,'startup_shutdown_passed':all(checks.values()),'exit_codes':exits,'crash_lines':crashes,'cleanup':result,'control_source_sha256':{k:v for k,v in load('source_snapshot')['sha256'].items() if k.startswith('src/')}};atomic_json(a.output,r);print(json.dumps({'checks':checks,'startup_shutdown_passed':r['startup_shutdown_passed']},indent=2))

atomic_json(folder/'startup_gate.json',r)
raise SystemExit(0 if r['startup_shutdown_passed'] else 2)
