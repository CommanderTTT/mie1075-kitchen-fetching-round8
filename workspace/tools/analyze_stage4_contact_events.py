#!/usr/bin/env python3
"""Source-stamped contact chronology; packet counts are not independent collisions."""
import json,bisect
from pathlib import Path
import numpy as np
from stage3_evidence_time import source_sim
R=Path(__file__).resolve().parents[1];out=R/'docs/verification/stage4/failure_analysis_20261026';summaries=json.loads((out/'relative_motion_summary.json').read_text());results=[]
for summary in summaries:
 s=R/summary['raw_session'];clock=np.array(json.loads((s/'clock.json').read_text()));fb=json.loads((s/'feedback.json').read_text());ft=[x['wall'] for x in fb];events=[];counts={k:0 for k in ['both','left_only','right_only','neither']}
 for packet in json.loads((s/'contacts.json').read_text()):
  t=source_sim(packet)
  if t is None:continue
  wall=float(np.interp(t,clock[:,1],clock[:,0]));idx=bisect.bisect_right(ft,wall)-1;step=fb[idx]['msg']['current_step'] if idx>=0 else 'INITIAL';contacts=packet['data'].get('contact',[]);names=[c.get('collision1',{}).get('name','')+' '+c.get('collision2',{}).get('name','') for c in contacts if c.get('position')];l=any('workpiece' in x and 'finger_left' in x for x in names);r=any('workpiece' in x and 'finger_right' in x for x in names);walls=[x for x in names if 'workpiece' in x and 'place_table' in x and 'wall_col' in x]
  if step=='NAVIGATE_TO_PLACE':counts['both' if l and r else 'left_only' if l else 'right_only' if r else 'neither']+=1
  if walls:events.append({'sim':float(t),'step':step,'pairs':walls})
 # Original physical-verifier results, not a new acceptance calculation.
 label=summary['session'];physical_paths={'stage3_success':'docs/verification/grasp_stage3/alignment_20261024/full_mission3/result_physical.json','stage4_success':'docs/verification/stage4/trials/20261025T191655Z_baseline_rA_oB_rep1/result_physical.json','stage4_failure1':'docs/verification/stage4/trials/20261025T190735Z_baseline_rA_oA_rep1/result_physical.json','stage4_failure4':'docs/verification/stage4/trials/20261026T163117Z_baseline_rB_oA_rep1/result_physical.json'};physical=json.loads((R/physical_paths[label]).read_text());opened=physical['release_opening_observed_wall'];open_sim=float(np.interp(opened,clock[:,0],clock[:,1]));first=events[0] if events else None
 results.append({'session':label,'transport_contact_packets':counts,'first_container_wall_contact':first,'release_opening_sim_approx':open_sim,'first_wall_minus_opening_sim_seconds':first['sim']-open_sim if first else None,'wall_contact_packet_count_all_recorded_time':len(events),'wall_contact_entry_count_all_recorded_time':sum(len(e['pairs']) for e in events),'legacy_packets_field_value':physical['container_wall_contact_packets_during_placement'],'legacy_field_unit':'Existing verifier appends once per contact entry, not once per message; historical field name says packets. Raw results preserved unchanged.','opening_axis_abs_z':physical['actual_object_at_opening']['upright_axis_abs_z'],'post_retreat_stable_upright':physical['post_retreat_stable_upright_verified'],'timing_note':'Contacts use native source simulation stamp; opening time mapped from original physical-verifier sampled wall event. Timing is approximate; not a new precise release command timestamp.'})
(out/'contact_event_chronology.json').write_text(json.dumps(results,indent=2)+'\n');print(json.dumps(results,indent=2))
