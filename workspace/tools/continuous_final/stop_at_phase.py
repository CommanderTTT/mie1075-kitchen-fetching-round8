#!/usr/bin/env python3
"""Bounded safety-workflow test helper; requests only the tracked owned stop."""
import argparse,json,subprocess,time
from pathlib import Path
R=Path(__file__).resolve().parents[2];p=argparse.ArgumentParser();p.add_argument('--trial',type=Path,required=True);p.add_argument('--step',default='PRECISION_PICKUP');a=p.parse_args();trial=a.trial.resolve();assert trial.is_relative_to(R/'log');start=time.monotonic()
while time.monotonic()-start<220:
 pointer=trial/'session.json'
 if pointer.exists():
  raw=Path(json.loads(pointer.read_text())['session']);file=raw/'continuous_events.jsonl'
  if file.exists():
   events=[json.loads(l) for l in file.read_text().splitlines()];event=next((e for e in reversed(events) if e['event']=='bt_feedback' and e.get('step')==a.step),None)
   if event:
    result=subprocess.run(['bash',str(R/'tools/continuous_final/demo.bash'),'stop','--output',str(trial)],capture_output=True,text=True);row={'trigger':event,'elapsed_wall':time.monotonic()-start,'returncode':result.returncode,'stdout':result.stdout,'stderr':result.stderr};(trial/'phase_stop_test.json').write_text(json.dumps(row,indent=2));print(json.dumps(row));raise SystemExit(result.returncode)
 if (trial/'run.json').exists():raise SystemExit('test ended before requested stop phase')
 time.sleep(.25)
raise SystemExit('bounded stop-phase test deadline; no unrelated processes affected')
