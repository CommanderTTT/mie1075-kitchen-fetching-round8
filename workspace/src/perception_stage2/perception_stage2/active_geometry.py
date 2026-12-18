"""Opt-in class geometry and timestamped multi-view consistency. No simulator inputs."""
import numpy as np
import cv2
from scipy.spatial.transform import Rotation
from .core import localize,SPECS
from .roi import observable_localize

def points(candidate,depth,k,transform):
    valid=(candidate['mask']>0)&np.isfinite(depth)&(depth>.1)&(depth<3)
    yy,xx=np.nonzero(valid)
    if len(xx)<40:raise ValueError('INSUFFICIENT_DEPTH')
    z=depth[yy,xx].astype(float)
    p=np.column_stack(((xx-k[2])*z/k[0],(yy-k[5])*z/k[4],z))
    return p@transform[:3,:3].T+transform[:3,3],xx,yy

def cuboid_top(candidate,depth,k,transform):
    """Known cuboid dimensions + directly observed complete rectangular top face.

    No cylinder axial-height gate. Complete metric face, 2D support, top-plane
    normal, planarity, nontruncation, corner support all required independently.
    Center uncertainty includes up to10% missing/eroded edge width; this mode is
    not an arbitrary-pose estimator or permission for grasp execution.
    """
    p,xx,yy=points(candidate,depth,k,transform)
    if np.any((xx<3)|(yy<3)|(xx>=depth.shape[1]-3)|(yy>=depth.shape[0]-3)):
        raise ValueError('BOX_FACE_IMAGE_TRUNCATED')
    # Direct observed horizontal face, allow small measurement tilt. Upright box
    # class prior is validated against plane normal, not imposed on noisy points.
    ztop=np.percentile(p[:,2],99)
    cap=p[p[:,2]>ztop-.008]
    if len(cap)<40:raise ValueError('BOX_TOP_INSUFFICIENT')
    # Plane least squares z=ax+by+c, robust residual pass, then refit.
    design=np.column_stack((cap[:,:2],np.ones(len(cap))));coef=np.linalg.lstsq(design,cap[:,2],rcond=None)[0]
    res=abs(design@coef-cap[:,2]);cap=cap[res<.003]
    if len(cap)<40:raise ValueError('BOX_TOP_NOT_PLANAR')
    design=np.column_stack((cap[:,:2],np.ones(len(cap))));coef=np.linalg.lstsq(design,cap[:,2],rcond=None)[0];res=abs(design@coef-cap[:,2]);normal=np.array([-coef[0],-coef[1],1.]);normal/=np.linalg.norm(normal)
    if normal[2]<np.cos(np.deg2rad(8)) or np.percentile(res,95)>.0025:raise ValueError('BOX_TOP_NORMAL_OR_RESIDUAL')
    rect=cv2.minAreaRect(cap[:,:2].astype(np.float32));center2=np.array(rect[0]);dims=np.array(rect[1]);width=SPECS['blue_box']['width']
    if not ((dims>=.9*width)&(dims<=1.08*width)).all():raise ValueError('BOX_TOP_DIMENSIONS_INCOMPLETE')
    corners=cv2.boxPoints(rect).astype(float)
    # Complete rectangular face must fill its area and support all four corners.
    hull=cv2.convexHull(cap[:,:2].astype(np.float32));fill=cv2.contourArea(hull)/max(1e-10,float(np.prod(dims)))
    if fill<.85 or any(np.min(np.linalg.norm(cap[:,:2]-c,axis=1))>.012 for c in corners):raise ValueError('BOX_TOP_CORNERS_UNOBSERVABLE')
    top=np.r_[center2,np.r_[center2,1.]@coef];center=top-normal*SPECS['blue_box']['height']/2
    edge=np.r_[corners[1]-corners[0],0.];edge-=normal*(edge@normal);edge/=np.linalg.norm(edge);rot=np.column_stack((edge,np.cross(normal,edge),normal));quat=Rotation.from_matrix(rot).as_quat()
    return {'position':center.tolist(),'orientation':quat.tolist(),'orientation_valid':True,'yaw_symmetry_period_rad':float(np.pi/2),'orientation_reason':'complete observed rectangular top; square yaw modulo pi/2','position_uncertainty_m':.010,'orientation_uncertainty_rad':.08,'geometry_prior':width,'surface_points':len(cap),'visible_height':float(np.ptp(p[:,2])),'fit_residual_m':float(np.median(res)),'observed_top_cap_valid':False,'height_inferred_from':'verified_cuboid_top','measured_top_dimensions_m':dims.tolist(),'top_fill':float(fill),'top_normal':normal.tolist(),'measurement_source':'RGB-D complete plane + known dimensions; no simulator pose'}

def class_localize(candidate,depth,k,transform):
    if candidate['class']=='blue_box':
        # Independent cuboid alternatives, not a weakened cylinder gate.
        try:return cuboid_top(candidate,depth,k,transform)
        except ValueError as top_error:
            try:
                pose=localize(candidate,depth,k,transform)
                if pose['height_inferred_from'] is not None:raise ValueError('BOX_SIDE_ENDPOINTS_UNVERIFIED')
                pose['position_uncertainty_m']=.02;return pose
            except ValueError as side_error:raise ValueError(str(top_error)+';'+str(side_error))
    # Cylinders retain strict endpoint evidence until better views supply it.
    return observable_localize(candidate,depth,k,transform)

class MultiViewFusion:
    """Common-frame, source-time gated stationary-scene fusion; reject conflicts.

    Transform observations at their own timestamps BEFORE calling add. Clears on
    request-class changes; never combines camera-coordinate points or stale data.
    """
    def __init__(self,max_age=15.,max_distance=.025):
        self.max_age=max_age;self.max_distance=max_distance;self.observations=[]
    def add(self,result,stamp,frame,now,view_id):
        if not result.get('success'):return {'success':False,'status':'INVALID_VIEW'}
        if frame not in ('base_link','base_footprint','map'):return {'success':False,'status':'UNSUPPORTED_FUSION_FRAME'}
        if now-stamp<-.02 or now-stamp>self.max_age:return {'success':False,'status':'STALE_VIEW'}
        cls=result['requested_class'];keep=[x for x in self.observations if x['class']==cls and x['frame']==frame and now-x['stamp']<=self.max_age and x['view']!=view_id]
        if keep and any(np.linalg.norm(np.array(result['position'])-x['position'])>self.max_distance for x in keep):return {'success':False,'status':'INCONSISTENT_VIEWS'}
        keep.append({'position':np.array(result['position']),'stamp':stamp,'class':cls,'frame':frame,'view':view_id,'uncertainty':result.get('position_uncertainty_m',.03)})
        self.observations=keep
        if len(keep)<2:return {'success':False,'status':'NEED_DISTINCT_VIEWS'}
        p=np.array([x['position'] for x in keep]);weights=1/np.maximum(.003,np.array([x['uncertainty'] for x in keep]))**2
        return {'success':True,'status':'OK','requested_class':cls,'frame_id':frame,'position':np.average(p,axis=0,weights=weights).tolist(),'observation_stamp_seconds':stamp,'distinct_views':len(keep),'position_uncertainty_m':float(max(x['uncertainty'] for x in keep)),'uncertainty_reduction_claimed':False,'orientation_valid':False,'stationary_scene_assumption':True}
