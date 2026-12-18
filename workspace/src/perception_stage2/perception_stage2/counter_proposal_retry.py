"""A weak proposal may request ONE fresh observation, never authorize a pose.
Original optimizer/quality/collision/ambiguity gates remain authoritative.
"""
import math
import numpy as np

def coherent(a,b):
 a=np.asarray(a,float);b=np.asarray(b,float)
 return bool(a.shape==(3,) and b.shape==(3,) and np.isfinite(a).all() and np.isfinite(b).all() and np.linalg.norm(a[:2]-b[:2])<=.025 and abs((a[2]-b[2]+math.pi)%(2*math.pi)-math.pi)<=.03)

def weak_reference(error):
 if str(error)!='checkpoint insufficient corroborating safe fit proposals':raise ValueError('fresh observation not eligible: '+str(error))
 rows=getattr(error,'candidates',[])
 if any(r['quality'] and r['original_trust_region_interior'] and r['known_region'] and r['first_hit_consistency']['passed'] and not r['footprint_safe'] for r in rows):raise ValueError('unsafe visible hypothesis')
 valid=[r for r in rows if r['quality'] and r['original_trust_region_interior'] and r['known_region'] and r['footprint_safe'] and r['first_hit_consistency']['passed']]
 # A singleton can trigger fresh acquisition. It cannot pass the unchanged
 # multi-start proposal checks on the next scan or directly publish a pose.
 if not 1 <= len(valid) <= 2 or any(not coherent(valid[0]['pose'], row['pose']) for row in valid[1:]):
  raise ValueError('fresh observation requires one or two coherent safe hypotheses')
 return np.asarray(min(valid,key=lambda r:r['score'])['pose'],float)

def verify_new_observation(weak,old_stamp,pose,new_stamp):
 if not math.isfinite(old_stamp+new_stamp) or new_stamp<=old_stamp or new_stamp-old_stamp>15.:raise ValueError('counter observation epoch/stamp inconsistent')
 if not coherent(weak,pose):raise ValueError('counter fresh observation disagrees with earlier safe hypotheses')
