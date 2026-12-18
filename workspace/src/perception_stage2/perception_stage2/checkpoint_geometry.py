"""Bounded coarse *proposal* for stationary known-map route checkpoints.
No truth inputs or commands. Original local trust regions are reused around
several seeds. Ambiguous solutions reject; fresh scans must verify the proposal.
"""
import math,numpy as np
from scipy.optimize import least_squares
from .laser_geometry import ExactSegmentResidual

class CheckpointProposalError(ValueError):
 def __init__(self,message,candidates):super().__init__(message);self.candidates=candidates

def westbound_return_zone(pose, checkpoint, footprint_safe):
 """Allow the shared return route's checked rectangular arrival envelope.

 Each coordinate stays within the original 0.65 m axial reach. The only
 addition is for the empty westbound checkpoint with clear space back to
 the known waypoint. This function only classifies a sensor fit.
 """
 offset=pose[:2]-checkpoint[:2]
 if np.any(np.abs(offset)>.65) or abs(math.remainder(pose[2]-math.pi,math.tau))>.30:
  return False
 for fraction in np.linspace(0.,1.,21):
  sample=np.r_[checkpoint[:2]+(1.-fraction)*offset,pose[2]]
  if not footprint_safe(sample):return False
 return True


def propose_checkpoint(local,starts,delta,lens,prior,checkpoint,footprint_safe,laser_origin,
                       yaw_seed_offsets=(0.,), westbound_return=False):
 prior=np.asarray(prior,float);checkpoint=np.asarray(checkpoint,float);bounds=np.array([.3,.6,.3]);rows=[];valid=[];unsafe_visible=False
 if np.linalg.norm(prior[:2]-checkpoint[:2])>.20:raise ValueError('checkpoint mapped arrival outside known routing gate')
 for dx in [-.25,0.,.25]:
  for dy in [-.25,0.,.25]:
   for yaw_seed_offset in yaw_seed_offsets:
    anchor=np.array([checkpoint[0]+dx,checkpoint[1]+dy,prior[2]]);f=ExactSegmentResidual(local,starts,delta,lens);fit=least_squares(f.residual,anchor+[0.,0.,yaw_seed_offset],jac=f.jacobian,bounds=(anchor-bounds,anchor+bounds),loss='soft_l1',f_scale=.025,max_nfev=80);q=fit.x;err=f.residual(q);quality=bool(np.median(err)<=.012 and np.mean(err<.03)>=.95);interior=bool(np.all(np.abs(q-anchor)<=bounds*.98));region=bool(np.linalg.norm(q[:2]-checkpoint[:2])<=.65 or (westbound_return and westbound_return_zone(q,checkpoint,footprint_safe)));safe=bool(footprint_safe(q));from .visible_laser_geometry import first_hit_consistency
    visible=first_hit_consistency(local,starts,delta,q,laser_origin);unsafe_visible|=bool(quality and interior and region and visible['passed'] and not safe);score=float(np.mean(np.minimum(err,.2)**2));row={'anchor':anchor.tolist(),'yaw_seed_offset':yaw_seed_offset,'pose':q.tolist(),'median_error':float(np.median(err)),'inlier_fraction':float(np.mean(err<.03)),'score':score,'quality':quality,'original_trust_region_interior':interior,'known_region':region,'footprint_safe':safe,'first_hit_consistency':visible};rows.append(row)
    if quality and interior and region and safe and visible['passed']:valid.append(row)
 if unsafe_visible:raise CheckpointProposalError('checkpoint physically unsafe visible map mode; cannot hide collision',rows)
 if len(valid)<3:raise CheckpointProposalError('checkpoint insufficient corroborating safe fit proposals',rows)
 best=min(valid,key=lambda r:r['score']);q=np.array(best['pose']);spread=np.array([r['pose'] for r in valid])-q;spread[:,2]=(spread[:,2]+math.pi)%(2*math.pi)-math.pi
 if np.any(np.linalg.norm(spread[:,:2],axis=1)>.025) or np.any(abs(spread[:,2])>.03):raise CheckpointProposalError('checkpoint ambiguous distinct map-fit solutions',rows)
 return q,{'candidates':rows,'accepted_seed_count':len(valid),'westbound_return_zone_enabled':bool(westbound_return),'single_solution_spread_xy_m':float(np.linalg.norm(spread[:,:2],axis=1).max()),'selected':best,'policy':'proposal only, not physical clearance proof; require new stationary3-scan verification before AMCL publication; no truth input','original_local_bounds':bounds.tolist(),'coarse_quality_stricter_than_original':True}
