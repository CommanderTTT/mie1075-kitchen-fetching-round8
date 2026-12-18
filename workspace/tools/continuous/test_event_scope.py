#!/usr/bin/env python3
"""Execute actual observer callback in isolation: old/new goal phase negative test."""
import ast,json,subprocess
from pathlib import Path
R=Path(__file__).resolve().parents[2]
def test(source):
 node=next(n for n in ast.parse(source).body if isinstance(n,ast.FunctionDef) and n.name=='mission_event');module=ast.fix_missing_locations(ast.Module(body=[node],type_ignores=[]));ns={'json':json,'active_goal':None,'current_step':None,'current_phase':None,'active_class':None,'latest_costmap':None,'streams':{'mission_events':[]}};exec(compile(module,'actual_observer_callback','exec'),ns)
 def event(kind,cls,goal=None,**kw):
  row={'event':kind,'active_class':cls,**kw}
  if goal is not None:row['goal_id']=goal
  class Msg:pass
  msg=Msg();msg.data=json.dumps(row);ns['mission_event'](msg)
 event('subtask_start','salt_jar');event('action_accepted','salt_jar',[1]);event('bt_feedback','salt_jar',[1],phase='PLACE_PHASE',step='STOW_ARM_PLACE');event('action_result','salt_jar',[1]);event('subtask_start','mustard_bottle');event('action_accepted','mustard_bottle',[2]);reset=ns['current_phase'] is None
 event('bt_feedback','mustard_bottle',[1],phase='PLACE_PHASE',step='STOW_ARM_PLACE');reject_old=ns['current_phase'] is None
 event('bt_feedback','mustard_bottle',[2],phase='PICK_PHASE',step='REACH_PICKUP');correct_pick=ns['current_phase']=='PICK_PHASE'
 event('bt_feedback','mustard_bottle',[2],phase='PLACE_PHASE',step='EXECUTE_PLACE');correct_place=ns['current_phase']=='PLACE_PHASE' and ns['current_step']=='EXECUTE_PLACE'
 return {'new_goal_clears_previous_placement_phase':reset,'stale_goal_feedback_ignored':reject_old,'valid_pick_feedback_processed':correct_pick,'actual_placement_monitor_remains_enabled':correct_place,'passed':reset and reject_old and correct_pick and correct_place}
old=subprocess.check_output(['git','show','9cc9eb5:tools/continuous/observe.py'],text=True);new=(R/'tools/continuous/observe.py').read_text();report={'actual_callback_AST_executed_no_ROS_or_physics':True,'before':test(old),'after':test(new),'thresholds_modified':False};assert not report['before']['passed'] and report['after']['passed'];out=R/'docs/verification/continuous_stove_delivery/20261029_011738/EVENT_SCOPE_REGRESSION.json';assert not out.exists();out.write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
