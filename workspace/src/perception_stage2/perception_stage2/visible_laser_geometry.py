"""Independent first-visible-static-segment consistency for 2D laser fits.
Nearest-surface ICP alone can match occluded/internal parallel faces. This check
uses the first ray intersection, with original perpendicular-error thresholds.
"""
import numpy as np

def first_hit_consistency(local,starts,delta,pose,laser_origin,minimum_range_m=0.):
 local=np.asarray(local);origin=np.asarray(laser_origin);rays=local-origin;observed=np.linalg.norm(rays,axis=1);unit=rays/np.maximum(observed[:,None],1e-12);c,s=np.cos(pose[2]),np.sin(pose[2]);rot=np.array([[c,s],[-s,c]]);world_origin=origin@rot+pose[:2];direction=unit@rot;difference=starts-world_origin
 cross=lambda a,b:a[...,0]*b[...,1]-a[...,1]*b[...,0]
 denominator=cross(direction[:,None,:],delta[None,:,:]);good=abs(denominator)>1e-9;safe=np.where(good,denominator,1.);distance=cross(difference,delta)[None,:]/safe;fraction=cross(difference[None,:,:],direction[:,None,:])/safe;valid=good&(distance>=0)&(fraction>=0)&(fraction<=1);dist=np.where(valid,distance,np.inf);chosen=np.argmin(dist,axis=1);predicted=dist[np.arange(len(dist)),chosen];incidence=abs(denominator[np.arange(len(dist)),chosen])/np.maximum(np.linalg.norm(delta[chosen],axis=1),1e-12);incidence=np.where(np.isfinite(predicted),incidence,1.);selected=incidence>=.25
 # A mapped surface before the sensor near limit can occlude or be clipped.
 # A farther reported return on that ray cannot corroborate this static view.
 # Keep the original >=40 remaining rays, error and inlier gates.
 if not np.isfinite(minimum_range_m) or minimum_range_m<0.:
  raise ValueError('invalid declared lidar minimum range')
 subrange=selected & (predicted<minimum_range_m)
 selected &= ~subrange
 error=(abs(predicted-observed)*incidence)[selected]
 report={'beams':int(len(error)),'median_first_hit_perpendicular_error_m':float(np.median(error)) if len(error) else None,'inlier_fraction_30mm':float(np.mean(error<.03)) if len(error) else 0.,'grazing_incidence_min':.25,'declared_minimum_range_m':float(minimum_range_m),'subrange_rays_excluded':int(np.count_nonzero(subrange)),'thresholds':'same18mm median /85percent30mm perpendicular inliers as original ICP; expected first hit rather than nearest arbitrary hidden face','passed':bool(len(error)>=40 and np.median(error)<=.018 and np.mean(error<.03)>=.85)}
 return report
