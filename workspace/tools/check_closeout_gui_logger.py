#!/usr/bin/env python3
"""Execute actual GUI audit block and save() with fake X11, including old failure."""
import argparse,ast,csv,json,pathlib,subprocess,time,types
R=pathlib.Path(__file__).resolve().parents[1];p=argparse.ArgumentParser();p.add_argument('--evidence-root',type=pathlib.Path,required=True);a=p.parse_args();D=a.evidence_root.resolve();src=ast.parse((R/'tools/run_three_object_trial.py').read_text());save_node=next(n for n in src.body if isinstance(n,ast.FunctionDef) and n.name=='save');audit=next(n for n in ast.walk(src) if isinstance(n,ast.If) and ast.unparse(n.test).startswith('gui_attempted and'))
folder=R/'log/three_object_closeout/20261028_150049/gui_logger_unit';folder.mkdir(exist_ok=True);trialfolder=folder/'trial';trialfolder.mkdir(exist_ok=True);item={'id':'gui_guard','kind':'observation','status':'running','source_commit':'unit'};window={'deadline_utc':'fixed-original-deadline'}
def fake_run(args,**kwargs):return types.SimpleNamespace(returncode=0,stdout=(' 0x123 "Gazebo Sim"\n' if '-root' in args else 'Map State: IsViewable'))
proxy=types.SimpleNamespace(run=fake_run,SubprocessError=subprocess.SubprocessError);env={'D':folder,'L':folder/'trials.json','folder':trialfolder,'item':item,'rows':[item],'window':window,'gui_attempted':True,'last_gui_audit':0.,'time':time,'subprocess':proxy,'json':json,'csv':csv}
exec(compile(ast.Module(body=[save_node],type_ignores=[]),'<actual save>','exec'),env);exec(compile(ast.Module(body=[audit],type_ignores=[]),'<actual GUI block>','exec'),env);assert env['window'] is window;env['save']();live=json.load(open(folder/'LIVE_STATUS.json'));assert live['deadline_utc']==window['deadline_utc'];visible=json.load(open(trialfolder/'gui_window_audit.json'));assert visible['details'][0]['viewable']
# Original regression: exact old loop variable shadows the budget dictionary.
exec("for window in ['0x123 Gazebo Sim']: pass",env)
try:env['save']();raise AssertionError('Original bug was not reproduced')
except AttributeError:old_reproduced=True
env['window']=window;env['last_gui_audit']=0.
def fail_run(*args,**kwargs):raise subprocess.TimeoutExpired('xwininfo',3)
proxy.run=fail_run;exec(compile(ast.Module(body=[audit],type_ignores=[]),'<GUI timeout>','exec'),env);env['save']();timeout=json.load(open(trialfolder/'gui_window_audit.json'));assert timeout['physics_continues']
report={'passed':True,'real_source_functions_executed':['GUI audit block','save()'],'visible_window_does_not_overwrite_budget':True,'old_bug_reproduced_as_negative_test':old_reproduced,'GUI_timeout_does_not_abort_physics':True,'fixed_deadline_preserved':True,'scope':'Offline source-function regression, fakeX11 only, no ROS/Gazebo start'};(D/'gui_logger_regression.json').write_text(json.dumps(report,indent=2)+'\n');print(report)
