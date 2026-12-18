#!/usr/bin/env python3
"""Regression for the actual evidence callback-key defect, without launching ROS."""
import ast,json
from pathlib import Path
p=Path(__file__).resolve().parents[1]/'continuous/observe.py';tree=ast.parse(p.read_text());keys=None;count=0
for node in ast.walk(tree):
 if isinstance(node,ast.DictComp) and any(isinstance(g.iter,ast.List) and any(isinstance(v,ast.Constant) and v.value=='mission_events' for v in g.iter.elts) for g in node.generators):keys={v.value for v in node.generators[0].iter.elts}
assert keys
for node in ast.walk(tree):
 if isinstance(node,ast.Subscript) and isinstance(node.value,ast.Name) and node.value.id=='streams':
  assert not isinstance(node.slice,ast.Tuple),'T01 malformed tuple key must never return'
  if isinstance(node.slice,ast.Constant):assert node.slice.value in keys,node.slice.value;count+=1
assert {'transport_monitor','execution_trajectories','controller_states','mission_events'}<=keys
print(json.dumps({'passed':True,'literal_callback_keys_checked':count,'stream_names':sorted(keys)},indent=2))
