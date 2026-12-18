#!/usr/bin/env python3
"""Audit exact outgoing refs and current files, reporting paths/rules, never secrets."""
import argparse,subprocess,re,json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def git(*args):return subprocess.check_output(['git',*args],cwd=ROOT)
def audit(refs):
 rows=git('rev-list','--objects',*refs).decode().splitlines();proc=subprocess.run(['git','cat-file','--batch-check=%(objectname) %(objecttype) %(objectsize) %(rest)'],cwd=ROOT,input='\n'.join(rows)+'\n',text=True,capture_output=True,check=True);blobs=[]
 for line in proc.stdout.splitlines():
  sha,kind,size,*path=line.split(' ',3)
  if kind=='blob':blobs.append((sha,int(size),path[0] if path else ''))
 patterns={'private_key':rb'-----BEGIN (?:RSA |EC |OPENSSH |DSA )?PRIVATE KEY-----','github_token':rb'\b(?:gh[pousr]_[A-Za-z0-9]{30,}|github_pat_[A-Za-z0-9_]{40,})\b','hf_token':rb'\bhf_[A-Za-z0-9]{25,}\b','aws_access_key':rb'\bAKIA[0-9A-Z]{16}\b','credential_url':rb'https?://[^\s/@:]+:[^\s/@]+@'}
 findings=[];generated=[];large=[]
 for sha,size,path in blobs:
  if size>=50*1024*1024:large.append({'path':path,'bytes':size,'sha':sha})
  if path.startswith(('build/','install/','log/','external/','.copied_workspace_artifacts/')) or path.endswith(('.tar.gz','.zip','.bag','.db3','.mcap')):generated.append({'path':path,'bytes':size,'sha':sha})
  data=git('cat-file','blob',sha)
  for rule,pattern in patterns.items():
   if re.search(pattern,data):findings.append({'path':path,'sha':sha,'rule':rule})
 gitlinks=[r.decode(errors='replace') for r in git('ls-files','--stage','-z').split(b'\0') if r.startswith(b'160000 ')]
 broken=[str(p.relative_to(ROOT)) for p in (ROOT/'src').rglob('*') if p.is_symlink() and not p.exists()]
 personal=[]
 for p in (ROOT/'src').rglob('*'):
  if p.is_file() and p.suffix in ['.py','.yaml','.xacro','.xml'] and '__pycache__' not in str(p):
   if re.search(rb'/home/[^/]+/mobile_manipulator_(?:dev|clean|checkpoint)|/mnt/[cd]/',p.read_bytes()):personal.append(str(p.relative_to(ROOT)))
 return {'refs':{r:git('rev-parse',r).decode().strip() for r in refs},'blobs':len(blobs),'uncompressed_blob_bytes':sum(x[1] for x in blobs),'secret_pattern_findings':findings,'generated_archive_or_restricted_paths':generated,'large_50MiB_plus':large,'gitlinks':gitlinks,'broken_source_symlinks':broken,'personal_workspace_paths_in_current_runtime_source':personal,'limitations':'Pattern scan is not proof of absence of every possible secret; paths/rules only, no secret contents printed'}
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--refs',nargs='+',required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();r=audit(a.refs);a.output.write_text(json.dumps(r,indent=2)+'\n');print(json.dumps({k:r[k] for k in ['refs','blobs','uncompressed_blob_bytes','secret_pattern_findings','large_50MiB_plus','gitlinks','broken_source_symlinks','personal_workspace_paths_in_current_runtime_source']},indent=2));print('Generated/restricted/archive history paths:',len(r['generated_archive_or_restricted_paths']))
