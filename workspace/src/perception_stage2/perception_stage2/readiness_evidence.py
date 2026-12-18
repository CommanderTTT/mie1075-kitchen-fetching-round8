"""Prospective initial evidence checks. Historical reports are never repaired.
This module recomputes numeric gates and replays the actual online input log.
"""
import hashlib,json,math
from pathlib import Path
from .joint_state_window import JointStateWindow,validate_fixture_window


def validate_readiness(folder, initial, spec, mission_id):
    folder=Path(folder);failures=[];snapshot={}
    def require(value, reason):
        if not value:failures.append(reason)
    try:
        file=folder/'initial_readiness.json';snapshot=json.loads(file.read_text())
        require(snapshot.get('schema')=='continuous-online-readiness-v1','wrong readiness schema')
        require(snapshot.get('passed') is True,'online readiness did not pass')
        require(snapshot.get('mission_id')==mission_id,'readiness belongs to another mission')
        require(initial is not None,'missing initial event')
        if initial:
            require(hashlib.sha256(file.read_bytes()).hexdigest()==initial.get('readiness_snapshot_sha256'),'snapshot hash mismatch / missing prospective reference')
            require(snapshot['captured_sim']<=initial['sim']+.002 and snapshot['captured_monotonic']<=initial['monotonic'],'snapshot collected after initial event')
        require(snapshot.get('configuration')==spec,'required configuration/spec mismatch')
        validation=validate_fixture_window(snapshot.get('joint_window'),spec)
        failures.extend(validation['failures'])
        require(abs(snapshot['joint_window']['captured_sim']-snapshot['captured_sim'])<1e-8,'joint and context clock mismatch')
        replay=JointStateWindow(spec);count=0
        with (folder/'initial_joint_inputs.jsonl').open() as stream:
            for line in stream:
                row=json.loads(line)
                if row['receipt_monotonic']>snapshot['captured_monotonic']:continue
                numeric=lambda arr:[float('nan') if v is None else v for v in arr]
                replay.ingest(row['names'],numeric(row['positions']),row['source_sim'],row['receipt_sim'],row['receipt_monotonic'],row['receipt_unix'],numeric(row['velocities']),numeric(row['efforts']),row['source'],row['dds_source_timestamp_ns']);count+=1
        reproduced=replay.snapshot(snapshot['captured_sim']);require(count>0,'missing online measured inputs');require(validate_fixture_window(reproduced,spec)['passed'],'online inputs do not reproduce a valid initial fixture')
        for name in spec['arm']+spec['fingers']:
            actual=snapshot['joint_window']['joints'].get(name,{});expected=reproduced['joints'].get(name,{})
            for key in ['position','velocity','effort','source_sim','receipt_sim','receipt_monotonic','source','clock_epoch']:
                require(actual.get(key)==expected.get(key),'snapshot does not match measured input replay: '+name+'/'+key)
        states=snapshot.get('controllers',{});require(all(states.get(v)=='active' for v in spec['required_controllers']),'controller inactive/missing')
        for name in ['map<-base_footprint','base_footprint<-ur5e_tool0']:
            tf=snapshot['tf'][name]['transform'];stamp=tf['header']['stamp'];age=snapshot['captured_sim']-stamp['sec']-stamp['nanosec']*1e-9
            require(-.02<=age<=.5,'missing/stale/future actual TF '+name)
        stamp=snapshot['amcl']['header']['stamp'];age=snapshot['captured_sim']-stamp['sec']-stamp['nanosec']*1e-9;require(-.02<=age<=.5,'missing/stale actual localization measurement')
        require(not snapshot.get('attached_ids'),'nonempty initial attachments')
        require(bool(snapshot.get('world_ids')) and len(set(snapshot['world_ids']))==len(snapshot['world_ids']),'missing/duplicate world scene')
        require(not any(x.startswith('payload_') or x=='target_payload' for x in snapshot['world_ids']),'old payload already in initial scene')
        state=snapshot['planning_scene_joint_state'];values=dict(zip(state['name'],state['position']))
        for name in spec['arm']+spec['fingers']:
            tolerance=spec['arm_tolerance'] if name in spec['arm'] else spec['finger_tolerance']
            require(name in values and abs(values[name]-snapshot['joint_window']['joints'][name]['position'])<tolerance,'CSM scene state mismatch '+name)
        publishers=snapshot.get('publishers',[])
        require(sum(p['node']=='joint_state_broadcaster' for p in publishers)==1,'required publisher authority missing/ambiguous')
        require(all(v['source'].startswith('/joint_states|frame:') for v in snapshot['joint_window']['joints'].values()),'required logical stream provenance missing')
    except (OSError,ValueError,TypeError,KeyError) as e:
        failures.append('missing/malformed readiness evidence: '+str(e))
    return {'passed':not failures,'failures':failures,'schema':'prospective-initial-evidence-v1','snapshot':snapshot,
            'policy':'No closest mixed-packet selection, no posthoc substitute; recompute same numeric limits and replay pre-motion online measured inputs. Missing evidence fails closed.'}
