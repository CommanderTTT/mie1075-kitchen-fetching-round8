"""Supported cuboid from an observed wide vertical face. No simulator inputs."""
import numpy as np

def fit_supported_box(body,points,camera,support,spec,support_points):
    xy=body[:,:2];step=max(1,len(xy)//3000);sample=xy[::step];rng=np.random.default_rng(107528);pairs=rng.integers(0,len(sample),size=(96,2));delta=sample[pairs[:,1]]-sample[pairs[:,0]];length=np.linalg.norm(delta,axis=1);good=length>.012
    if not good.any():raise ValueError('BOX_FACE_UNOBSERVABLE')
    tangent=delta[good]/length[good,None];normals=np.c_[-tangent[:,1],tangent[:,0]];offset=np.sum(normals*sample[pairs[good,0]],axis=1);distance=abs(sample@normals.T-offset);index=int(np.argmax(np.sum(distance<.0015,axis=0)));face=xy[abs(xy@normals[index]-offset[index])<.002]
    if len(face)<60 or len(face)<.45*len(xy):raise ValueError('BOX_PLANE_INSUFFICIENT')
    mean=face.mean(axis=0);eigen,basis=np.linalg.eigh(np.cov(face.T));normal=basis[:,0];axis=basis[:,1]
    if np.sqrt(max(eigen[0],0))>.002:raise ValueError('BOX_NONPLANAR_FACE')
    if np.dot(normal,camera[:2]-mean)<0:normal=-normal
    projection=face@axis;lo,hi=np.percentile(projection,[1,99]);span=hi-lo
    # Distinguish50mm wide face from40mm narrow face. Missing edges are not
    # silently completed; require >=86% of the wide face, reject ambiguous views.
    if not .86*spec['width']<=span<=1.08*spec['width']:raise ValueError('BOX_WIDE_FACE_EDGES_UNOBSERVABLE')
    surface=mean+axis*((lo+hi)/2-mean@axis);center=surface-normal*spec['depth']/2
    residual=abs((face-mean)@normal)
    if np.percentile(residual,95)>.003:raise ValueError('BOX_FACE_RESIDUAL')
    yaw=float(np.arctan2(axis[1],axis[0]));yaw=(yaw+np.pi/2)%np.pi-np.pi/2
    if np.percentile(points[:,2],99)>support+spec['height']+.01:raise ValueError('BOX_HEIGHT_MISMATCH')
    return {'observed_top_cap_valid':False,'height_inferred_from':'known_cuboid_dimensions_and_observed_support','position':[float(center[0]),float(center[1]),support+spec['height']/2],'orientation':[0.,0.,float(np.sin(yaw/2)),float(np.cos(yaw/2))],'orientation_valid':True,'orientation_reason':'observed wide vertical face and both tangent edges; yaw modulo pi, support upright prior','position_uncertainty_m':.01,'yaw_uncertainty_rad':.06,'face_normal_xy':normal.tolist(),'observed_face_span_m':float(span),'known_width_m':spec['width'],'known_depth_m':spec['depth'],'fit_residual_m':float(np.median(residual)),'surface_points':len(body),'visible_height':float(np.ptp(body[:,2])),'support_z':support,'support_points':len(support_points),'object_origin':'cuboid geometric centre','bottom_offset_m':-spec['height']/2,'grasp_center_z_offset':spec['grasp_height_offset'],'scope':'stationary upright pickup only; not held-pose estimation'}
