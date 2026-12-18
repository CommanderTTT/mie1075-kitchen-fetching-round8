#!/usr/bin/env python3
"""Recording-only wrapper reuses frozen fetch entry point; no robot commands added."""
import argparse,json,os,subprocess,sys,time,signal
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--id',required=True);p.add_argument('--target',required=True);p.add_argument('--arrangement',choices=['A','B'],required=True);p.add_argument('--probe',action='store_true');a=p.parse_args();r=Path(__file__).resolve().parents[2];state=json.load(open(r/'log/rc4_recording/current.json'));d=Path(state['docs']);l=Path(state['logs']);folder=l/a.id;fixture=l/(a.id+'_fixture');assert not folder.exists();subprocess.run([sys.executable,str(r/'tools/recording/prepare_rc4_capture.py'),'--output',str(fixture),'--target',a.target,'--arrangement',a.arrangement],check=True)
env=os.environ.copy();env.update(THREE_OBJECT_EVIDENCE_ROOT=str(d),THREE_OBJECT_LOG_ROOT=str(l),THREE_OBJECT_CONTROL_SOURCE='95aae57812c836dca865d907e3b880b5cfcc4d83',THREE_OBJECT_COHORT_ID='RC4_recording_separate');cmd=[sys.executable,str(r/'tools/fetch_three_object.py'),'--target',a.target,'--arrangement',a.arrangement,'--mode','perception' if a.probe else 'mission','--headless','--campaign-dir',str(d),'--fixture',str(fixture),'--output',str(folder),'--seconds','150' if a.probe else '850'];log=(l/(a.id+'_recording_wrapper.log')).open('w');proc=subprocess.Popen(cmd,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True);events=[];session=None;rec=None;stopped=False;start=time.monotonic();(l/'raw').mkdir(exist_ok=True);paths={'overview':str(l/'raw'/(a.id+'_overview.mp4'))};meta=l/(a.id+'_encoder.json');stopfile=l/(a.id+'_encoder.stop')
def save():
 (l/(a.id+'_capture.json')).write_text(json.dumps({'id':a.id,'target':a.target,'arrangement':a.arrangement,'probe':a.probe,'paths':paths,'events':events,'session':str(session) if session else None,'wrapper_pid':os.getpid(),'runner_pid':proc.pid,'encoder_metadata':str(meta),'timing':'independent encoder wall-clock CFR25; no missing-frame time compression','source_control':'95aae57812c836dca865d907e3b880b5cfcc4d83'},indent=2)+'\n')
def finish():
 global stopped
 t=time.monotonic();stopfile.write_text(str(t));rec.wait(timeout=35);assert rec.returncode==0 and json.load(open(meta)).get('finalized');events.append({'view':'overview','action':'stop','wall_begin':t,'wall_end':time.monotonic(),'response':'independent encoder finalized'});stopped=True;save()
save()
try:
 while proc.poll() is None:
  pointer=folder/'session.json'
  if pointer.exists():session=Path(json.load(open(pointer))['session'])
  if session and (session/'environment.json').exists() and rec is None:
   ee=env.copy();ee.update(json.load(open(session/'environment.json')));rec=subprocess.Popen([sys.executable,str(r/'tools/recording/live_gz_video.py'),'--output',paths['overview'],'--metadata',str(meta),'--stop-file',str(stopfile)],env=ee,stdout=(l/(a.id+'_encoder.log')).open('w'),stderr=subprocess.STDOUT)
  if rec and rec.poll() is not None and not stopped:raise RuntimeError('Encoder exited before requested finalization')
  if rec and meta.exists() and not any(e.get('action')=='start' for e in events):
   mm=json.load(open(meta));events.append({'view':'overview','action':'start','wall_begin':mm['start_wall'],'wall_end':mm['start_wall'],'response':'first live image and writer ready'});save()
   if (session/'initial_request.json').exists() and json.load(open(session/'initial_request.json'))['wall']<=mm['start_wall']:raise RuntimeError('Capture started after initial request')
  if meta.exists() and not stopped:
   mm=json.load(open(meta));ready=a.probe and time.monotonic()-mm['start_wall']>=14
   if a.probe and not any(e.get('action')=='camera_motion' for e in events) and time.monotonic()-mm['start_wall']>=5:
    ee=env.copy();ee.update(json.load(open(session/'environment.json')));q=subprocess.run(['gz','service','-s','/world/simple_maze/set_pose','--reqtype','gz.msgs.Pose','--reptype','gz.msgs.Boolean','--timeout','3000','--req','name:"recording_spectator", position:{x:0.5,y:0,z:14}, orientation:{y:0.70710678,w:0.70710678}'],env=ee,capture_output=True,text=True,timeout=5);events.append({'action':'camera_motion','wall':time.monotonic(),'response':q.stdout,'scope':'spectator only during no-mission probe'});save()
   result=session/'mission_action_result.json';progress=session/'journal_checkpoint.json'
   if not a.probe and result.exists() and progress.exists():ready=float(json.load(open(progress))['sim'])-float(json.load(open(result))['finished_sim'])>=12
   if ready:finish()
  if a.probe and stopped:os.kill(json.load(open(folder/'session.json'))['driver_pid'],signal.SIGTERM)
  if time.monotonic()-start>(240 if a.probe else 960):raise TimeoutError('bounded recording deadline')
  time.sleep(.3)
except BaseException as ex:
 events.append({'error':repr(ex),'wall':time.monotonic()});save()
 if rec and rec.poll() is None:
  try:finish()
  except Exception:rec.send_signal(signal.SIGINT);rec.wait(timeout=30)
 if (folder/'session.json').exists():
  try:os.kill(json.load(open(folder/'session.json'))['driver_pid'],signal.SIGTERM)
  except ProcessLookupError:pass
 raise
finally:
 if rec and rec.poll() is None:
  try:finish()
  except Exception:rec.send_signal(signal.SIGINT);rec.wait(timeout=30)
 try:proc.wait(timeout=90)
 except subprocess.TimeoutExpired:proc.terminate();proc.wait(timeout=20)
 log.close();events.append({'runner_exit':proc.returncode,'wall':time.monotonic(),'recorders_finalized':stopped});save()
assert meta.exists() and stopped,'No complete finalized capture'
print(l/(a.id+'_capture.json'))
