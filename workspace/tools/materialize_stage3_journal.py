#!/usr/bin/env python3
"""Recover durable telemetry to a NEW directory without replacing raw evidence."""
import argparse,json
from pathlib import Path
from stage3_durable_evidence import atomic_json,ROOT
p=argparse.ArgumentParser();p.add_argument('session',type=Path);p.add_argument('--output-dir',type=Path,required=True);a=p.parse_args();source=a.session.resolve();out=a.output_dir.resolve();assert source.is_relative_to(ROOT) and out.is_relative_to(ROOT);out.mkdir(parents=True,exist_ok=False)
for file in (source/'journal').glob('*.jsonl'):
 values=[];truncated=0
 for i,line in enumerate(file.read_text().splitlines()):
  try:values.append(json.loads(line))
  except json.JSONDecodeError:truncated+=1
 atomic_json(out/(file.stem+'.json'),values)
 if truncated:atomic_json(out/(file.stem+'_incomplete.json'),{'invalid_lines':truncated,'source_preserved':str(file)})
print(out)
