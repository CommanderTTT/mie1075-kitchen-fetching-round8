"""Read-only classification of the recorded stationary startup; not a bug fix."""
import json
from pathlib import Path
def assess_shutdown_only(session,gate):
    session=Path(session);text=(session/'startup.log').read_text(errors='replace')
    events=[json.loads(line) for line in (session/'process_events.jsonl').read_text().splitlines() if line.strip()]
    exits=[e for e in events if e['kind']=='exit'];bad=[e for e in exits if e['returncode'] not in [0,-2,130]]
    moveit=[e for e in bad if 'move_group' in (e['name'] or '') and e['returncode']==-11]
    approved_codes=bool(bad) and all(('move_group' in (e['name'] or '') and e['returncode']==-11) or ('gazebo' in (e['name'] or '') and e['returncode']==-15) for e in bad)
    signal=text.find('[move_group-');signal_line=next((line for line in text.splitlines() if 'move_group' in line and 'signal_handler(SIGINT/SIGTERM)' in line),'')
    deleting=text.find('Deleting MoveItCpp');segfault=text.find('Segmentation fault',deleting)
    checks={k:gate['checks'][k] for k in ['stationary_startup_passed','mission_never_sent','gui_visible','all_launched_processes_exited','no_remaining_owned_processes','no_write_scope_violations','observer_exit_zero','live_checkpoint_written']}
    checks.update(only_known_shutdown_exit_codes=approved_codes,moveit_shutdown_before_destructor_crash=bool(signal_line and text.find(signal_line)<deleting<segfault),single_moveit_crash=len(moveit)==1,no_recorded_active_process_failure=not (session/'crash_stop.json').exists(),gazebo_sigterm_explicit='escalating to \'SIGTERM\'' in text and 'sending signal \'SIGTERM\'' in text)
    return {'session':str(session),'checks':checks,'eligible_with_explicit_shutdown_defect_acceptance':all(checks.values()),'bug_fixed':False,'known_limitation':'MoveIt SIGSEGV during destructor after its own SIGINT; Gazebo SIGTERM intentionally sent by launch timeout policy','causal_limit':'No all-thread crash dump; cannot establish issue2664 or a specific ownership race from stack alone'}
