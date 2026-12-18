#!/usr/bin/env python3
"""Read-only OS sampler for one identity-checked driver and its descendants."""
import argparse,time,json,signal
from pathlib import Path
import psutil
from stage3_durable_evidence import atomic_json
p=argparse.ArgumentParser();p.add_argument('--pid',type=int,required=True);p.add_argument('--start-ticks',required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();root=psutil.Process(a.pid);identity=lambda:Path(f'/proc/{a.pid}/stat').read_text().rsplit(')',1)[1].split()[19];assert identity()==a.start_ticks;running=True;rows=[];last={};threads={};labels={};prior=time.monotonic()
def stop(*_):
 global running
 running=False
signal.signal(signal.SIGTERM,stop);signal.signal(signal.SIGINT,stop)
while running:
 try:
  if not root.is_running() or root.status()==psutil.STATUS_ZOMBIE or identity()!=a.start_ticks:break
  now=time.monotonic();dt=now-prior;procs=[];top=[]
  for q in [root]+root.children(recursive=True):
   try:
    c=q.cpu_times();v=c.user+c.system;old=last.get(q.pid);last[q.pid]=v;labels[str(q.pid)]={'name':q.name(),'command':q.cmdline()};procs.append({'pid':q.pid,'cpu_core_percent':100*(v-old)/dt if old is not None else None,'rss':q.memory_info().rss})
    for t in q.threads():
     k=(q.pid,t.id);v=t.user_time+t.system_time;old=threads.get(k);threads[k]=v
     if old is not None and (v-old)/dt>.01:top.append({'pid':q.pid,'tid':t.id,'cpu_core_percent':100*(v-old)/dt})
   except (psutil.NoSuchProcess,psutil.AccessDenied):pass
  rows.append({'wall':now,'per_cpu_percent':psutil.cpu_percent(percpu=True),'memory':dict(psutil.virtual_memory()._asdict()),'swap':dict(psutil.swap_memory()._asdict()),'processes':procs,'top_threads':sorted(top,key=lambda x:-x['cpu_core_percent'])[:16]});prior=now;atomic_json(a.output,{'labels':labels,'samples':rows});time.sleep(2)
 except (psutil.NoSuchProcess,FileNotFoundError):break
atomic_json(a.output,{'labels':labels,'samples':rows,'finished':True})
