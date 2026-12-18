"""Opt-in bounded cuboid top inference; no simulator inputs or corner fabrication."""
import numpy as np
from scipy.spatial.transform import Rotation
from .active_geometry import points,class_localize
from .core import SPECS

def bounded_top(candidate,depth,k,transform):
    p,xx,yy=points(candidate,depth,k,transform)
    top=float(np.percentile(p[:,2],99));cap=p[p[:,2]>top-.008]
    if len(cap)<40:raise ValueError('BOUNDED_TOP_INSUFFICIENT')
    design=np.column_stack((cap[:,:2],np.ones(len(cap))));coef=np.linalg.lstsq(design,cap[:,2],rcond=None)[0];cap=cap[abs(design@coef-cap[:,2])<.003]
    if len(cap)<40:raise ValueError('BOUNDED_TOP_NOT_PLANAR')
    design=np.column_stack((cap[:,:2],np.ones(len(cap))));coef=np.linalg.lstsq(design,cap[:,2],rcond=None)[0];res=abs(design@coef-cap[:,2]);r95=float(np.percentile(res,95));normal=np.r_[-coef[:2],1.];normal/=np.linalg.norm(normal)
    if normal[2]<np.cos(np.deg2rad(8)) or r95>.0025:raise ValueError('BOUNDED_TOP_NORMAL_OR_RESIDUAL')
    # Tangent-plane points: every observed point must fit a known100mm square.
    origin=np.mean(cap,axis=0);ex=np.array([1.,0,0]);ex-=normal*(ex@normal);ex/=np.linalg.norm(ex);ey=np.cross(normal,ex);basis=np.column_stack((ex,ey));uv=(cap-origin)@basis;width=SPECS['blue_box']['width'];noise=max(.001,2*r95);domains=[];angles=[]
    for angle in np.deg2rad(np.arange(0,90,.5)):
        ca,sa=np.cos(angle),np.sin(angle);axes=np.array([[ca,-sa],[sa,ca]]);q=uv@axes;lo=q.max(0)-width/2-noise;hi=q.min(0)+width/2+noise
        if np.any(lo>hi):continue
        corners=np.array([[x,y] for x in [lo[0],hi[0]] for y in [lo[1],hi[1]]])@axes.T;domains.extend(corners);angles.append(angle)
    if not domains:raise ValueError('NO_DIMENSION_CONSISTENT_BOX')
    domains=np.array(domains);mid=(domains.min(0)+domains.max(0))/2;center_radius=float(np.max(np.linalg.norm(domains-mid,axis=1)))
    # Circular yaw modulo90: reject broad or disconnected feasible orientations.
    angles=np.array(angles);z=np.mean(np.exp(4j*angles));yaw=float(np.angle(z)/4);yaw_bound=float(np.max(abs(np.angle(np.exp(4j*(angles-yaw))))/4))+np.deg2rad(.25)
    normal_uncertainty=max(.02,float(r95/max(.01,np.min(np.ptp(uv,axis=0)))))
    grid_margin=width*np.sqrt(2)*np.deg2rad(.25)
    uncertainty=center_radius+grid_margin+.003+SPECS['blue_box']['height']/2*normal_uncertainty
    if uncertainty>.010:raise ValueError('BOX_CENTER_INTERVAL_TOO_WIDE')
    if yaw_bound>.08:raise ValueError('BOX_YAW_INTERVAL_TOO_WIDE')
    axis=ex*np.cos(yaw)+ey*np.sin(yaw);rot=np.column_stack((axis,np.cross(normal,axis),normal));center=origin+basis@mid-normal*SPECS['blue_box']['height']/2
    return {'position':center.tolist(),'orientation':Rotation.from_matrix(rot).as_quat().tolist(),'orientation_valid':True,'yaw_symmetry_period_rad':float(np.pi/2),'orientation_reason':'bounded known square on measured plane; yaw modulo90','position_uncertainty_m':uncertainty,'orientation_uncertainty_rad':yaw_bound+normal_uncertainty,'center_feasible_radius_m':center_radius,'grid_margin_m':grid_margin,'yaw_feasible_bound_rad':yaw_bound,'feasible_yaw_samples':len(angles),'surface_points':len(cap),'fit_residual_m':float(np.median(res)),'visible_height':float(np.ptp(p[:,2])),'height_inferred_from':'bounded_observed_cuboid_top','observed_top_cap_valid':False,'geometry_prior':width,'top_normal':normal.tolist(),'measurement_source':'RGB-D plane; union of dimension-consistent center intervals, no hidden corners/truth','interval_noise_m':noise}

def improved_localize(candidate,depth,k,transform):
    if candidate['class']!='blue_box':return class_localize(candidate,depth,k,transform)
    try:return class_localize(candidate,depth,k,transform)
    except ValueError as old_error:
        try:return bounded_top(candidate,depth,k,transform)
        except ValueError as error:raise ValueError(str(old_error)+';'+str(error))
