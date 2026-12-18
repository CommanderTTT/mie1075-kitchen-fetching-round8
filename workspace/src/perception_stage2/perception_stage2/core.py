"""Detector-independent RGB-D geometry. No simulator truth is accepted here."""
import time
import cv2
import numpy as np
from scipy.optimize import least_squares
from .kitchen_registry import OBJECTS

CLASSES=('yellow_cylinder','blue_box','green_cylinder')
SPECS={'yellow_cylinder':{'hsv':((15,80,50),(40,255,255)),'height':.4,'radius':.03},
       'blue_box':{'hsv':((95,100,40),(135,255,255)),'height':.14,'width':.10},
       'green_cylinder':{'hsv':((40,80,45),(85,255,255)),'height':.20,'radius':.035}}

SPECS.update({name:{'hsv':tuple(map(tuple,spec['hsv'])),'height':spec['height'],'radius':spec['radius']} for name,spec in OBJECTS.items()})

def color_candidates(image, requested):
    if requested not in SPECS:raise ValueError('UNSUPPORTED_CLASS')
    hsv=cv2.cvtColor(image,cv2.COLOR_BGR2HSV);lo,hi=SPECS[requested]['hsv']
    binary=cv2.inRange(hsv,np.array(lo),np.array(hi));binary=cv2.morphologyEx(binary,cv2.MORPH_OPEN,np.ones((3,3),np.uint8))
    contours,_=cv2.findContours(binary,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE);out=[]
    for c in contours:
        area=cv2.contourArea(c);x,y,w,h=cv2.boundingRect(c);hull=cv2.contourArea(cv2.convexHull(c))
        if area<45 or min(w,h)<4 or hull<=0:continue
        solidity=area/hull;fill=area/(w*h);aspect=max(w,h)/min(w,h)
        if requested in OBJECTS:
            # Short kitchen objects may appear rolled in the wrist view.
            # Use the same occupancy criterion in the object's oriented box.
            (_, _),(rw,rh),_=cv2.minAreaRect(c)
            if min(rw,rh)<=0:continue
            fill=area/(rw*rh);aspect=max(rw,rh)/min(rw,rh)
        # Camera may be rolled; accept either portrait/landscape silhouette.
        # Metric 3-D geometry later rejects same-colour wrong-sized candidates.
        if solidity<.75 or fill<.45 or aspect>14:continue
        mask=np.zeros(binary.shape,np.uint8);cv2.drawContours(mask,[c],-1,255,-1)
        mask=cv2.erode(mask,np.ones((3,3),np.uint8))
        out.append({'class':requested,'confidence':float(min(.99,solidity*fill+.1)),
                    'bbox':[x,y,w,h],'mask':mask,'area':float(area)})
    return sorted(out,key=lambda x:-x['confidence'])

class YoloDetector:
    def __init__(self,weights):
        import torch
        torch.set_num_threads(4)
        from ultralytics import YOLO
        self.model=YOLO(weights)
        if not set(self.model.names.values()).issubset(set(SPECS)) or not self.model.names:raise ValueError('Unverified detector class mapping')
    def __call__(self,image,requested):
        if requested not in self.model.names.values():raise ValueError('MODEL_DOES_NOT_SUPPORT_REQUESTED_CLASS')
        out=[]
        for result in self.model.predict(image,verbose=False,conf=.25):
            for box in result.boxes:
                name=result.names[int(box.cls.item())]
                if name!=requested:continue
                x1,y1,x2,y2=map(int,box.xyxy[0].tolist());mask=np.zeros(image.shape[:2],np.uint8)
                x1,y1=max(0,x1),max(0,y1);x2,y2=min(image.shape[1],x2),min(image.shape[0],y2)
                # Foreground extraction uses depth later, never simulator truth.
                mask[y1:y2,x1:x2]=255
                out.append({'class':name,'confidence':float(box.conf.item()),'bbox':[x1,y1,x2-x1,y2-y1],'mask':mask})
        return out

def rotation(q):
    q=np.asarray(q,float);norm=np.linalg.norm(q)
    if norm<1e-8:raise ValueError('INVALID_TF_QUATERNION')
    x,y,z,w=q/norm
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])

def localize(candidate,depth,k,transform):
    """Metric geometry fit in z-up robot frame; upright object class prior.

    Returns center, not bbox center pixel. Cylinder radius is a class prior;
    unobservable cylinder yaw is deliberately not returned as an estimate.
    """
    mask=candidate['mask']
    if mask.shape!=depth.shape:raise ValueError('UNALIGNED_DIMENSIONS')
    fx,fy,cx,cy=map(float,[k[0],k[4],k[2],k[5]])
    if min(fx,fy)<=0 or not np.isfinite([fx,fy,cx,cy]).all():raise ValueError('INVALID_INTRINSICS')
    valid=(mask>0)&np.isfinite(depth)&(depth>.1)&(depth<3)
    yy,xx=np.nonzero(valid)
    if len(xx)<25:raise ValueError('INSUFFICIENT_DEPTH')
    z=depth[yy,xx].astype(float)
    # Densest 4-cm depth bin, expanded around its median; rejects background and
    # most counter pixels for detector boxes, while segmentation masks are tight.
    bins=np.floor(z/.04).astype(int);peak=np.bincount(bins).argmax();near=np.abs(z-(peak+.5)*.04)<.12
    xx,yy,z=xx[near],yy[near],z[near]
    if len(z)<25:raise ValueError('INSUFFICIENT_FOREGROUND_DEPTH')
    pts=np.column_stack(((xx-cx)*z/fx,(yy-cy)*z/fy,z))
    pts=pts@transform[:3,:3].T+transform[:3,3]
    spec=SPECS[candidate['class']];lo,hi=np.percentile(pts[:,2],[2,98]);height=hi-lo
    if not (.3 if 'radius' in spec else .4)*spec['height']<height<1.2*spec['height']:raise ValueError('GEOMETRY_OR_OCCLUSION_REJECTED')
    center_z=(lo+hi)/2;inferred_end=None
    # A border-clipped silhouette midpoint is biased. Infer center only when
    # one vertical endpoint is still visible and class height is known.
    border=(xx<3)|(yy<3)|(xx>=depth.shape[1]-3)|(yy>=depth.shape[0]-3)
    if border.any():
        bz=pts[border,2];low_clip=np.percentile(bz,5)<lo+.15*height;high_clip=np.percentile(bz,95)>hi-.15*height
        if low_clip==high_clip:raise ValueError('CLIPPED_HEIGHT_UNOBSERVABLE')
        center_z=hi-spec['height']/2 if low_clip else lo+spec['height']/2
        inferred_end='visible_top' if low_clip else 'visible_bottom'
    elif height<.85*spec['height']:
        # A gripper may occlude the lower endpoint without clipping the image.
        # Infer height only from an observed 2-D top-cap plane, not a side line.
        top=float(np.percentile(pts[:,2],99.5));cap=pts[pts[:,2]>top-.004]
        if 'radius' not in spec or len(cap)<25:raise ValueError('OCCLUDED_HEIGHT_UNOBSERVABLE')
        eigen=np.linalg.eigvalsh(np.cov(cap[:,:2].T))
        if np.std(cap[:,2])>.003 or eigen[0]<(spec['radius']*.15)**2:raise ValueError('TOP_CAP_UNOBSERVABLE')
        center_z=top-spec['height']/2;inferred_end='observed_top_cap'

    middle=pts[np.abs(pts[:,2]-center_z)<.3*spec['height']]
    if len(middle)<20:raise ValueError('INSUFFICIENT_SURFACE')
    view=np.median(middle[:,:2],axis=0)-transform[:2,3];view/=max(np.linalg.norm(view),1e-8)
    orientation=[0.,0.,0.,1.];orientation_valid=False;yaw_period=None;cap_verified=False
    if 'radius' in spec:
        radius=spec['radius'];initial=np.median(middle[:,:2],axis=0)+radius*view
        fit=least_squares(lambda c:np.linalg.norm(middle[:,:2]-c,axis=1)-radius,initial,loss='soft_l1',f_scale=.002,max_nfev=50)
        center=fit.x;residual=float(np.median(np.abs(np.linalg.norm(middle[:,:2]-center,axis=1)-radius)))
        if not fit.success or residual>.012 or np.linalg.norm(center-initial)>.08:raise ValueError('CYLINDER_FIT_REJECTED')
        top=float(np.percentile(pts[:,2],99.5));cap=pts[pts[:,2]>top-.004]
        if len(cap)>=25:
            eigen=np.linalg.eigvalsh(np.cov(cap[:,:2].T));inner=np.linalg.norm(cap[:,:2]-center,axis=1)<.8*radius
            cap_verified=bool(np.std(cap[:,2])<=.003 and eigen[0]>=(radius*.15)**2 and inner.sum()>=10 and inner.mean()>=.15)
        if inferred_end=='observed_top_cap' and not cap_verified:raise ValueError('TOP_CAP_INTERIOR_UNOBSERVABLE')
    else:
        # Robust observed vertical face line in robot XY. Square box yaw is
        # observable only modulo pi/2. Reject partial/multi-face ambiguity.
        xy=middle[::max(1,len(middle)//600),:2];rng=np.random.default_rng(1075);best=None
        for _ in range(48):
            pair=rng.choice(len(xy),2,replace=False);direction=xy[pair[1]]-xy[pair[0]];length=np.linalg.norm(direction)
            if length<.025:continue
            tangent=direction/length;normal=np.array([-tangent[1],tangent[0]])
            distance=np.abs((xy-xy[pair[0]])@normal);inliers=distance<.003
            if best is None or inliers.sum()>best[0]:best=(int(inliers.sum()),tangent,normal,inliers)
        if best is None:raise ValueError('BOX_FACE_UNOBSERVABLE')
        count,tangent,normal,inliers=best;surface=xy[inliers]
        if normal@view<0:normal=-normal
        lateral=np.percentile(surface@tangent,[2,98]);span=lateral[1]-lateral[0]
        if span<.6*spec['width'] or count/len(xy)<.5:raise ValueError('BOX_FACE_UNOBSERVABLE')
        center=tangent*float(np.mean(lateral))+normal*(float(np.median(surface@normal))+.5*spec['width'])
        residual=float(np.median(np.abs(surface@normal-np.median(surface@normal))))
        yaw=float(np.arctan2(normal[1],normal[0]));orientation=[0.,0.,float(np.sin(yaw/2)),float(np.cos(yaw/2))];orientation_valid=True;yaw_period=float(np.pi/2)
    return {'position':[float(center[0]),float(center[1]),float(center_z)],'orientation':orientation,
            'orientation_valid':orientation_valid,'yaw_symmetry_period_rad':yaw_period,'orientation_reason':'observed box face, modulo pi/2' if orientation_valid else 'upright cylinder prior; axial yaw unobservable',
            'observed_top_cap_valid':cap_verified,'height_inferred_from':inferred_end,'surface_points':len(pts),'visible_height':float(height),'fit_residual_m':residual,
            'position_uncertainty_m':.03,'geometry_prior':spec.get('radius',spec.get('width'))}

def process(image,depth,k,transform,requested,detector=color_candidates,localizer=localize):
    if requested in OBJECTS and localizer is localize:
        from .kitchen_localize import localize_supported
        localizer=localize_supported
    start=time.perf_counter();result={'requested_class':requested,'detected_class':None,'success':False,'status':'NO_DETECTION','confidence':0.}
    try:
        if requested not in SPECS:raise ValueError('UNSUPPORTED_CLASS')
        candidates=detector(image,requested);valid=[];rejected=[];valid_by_index={};errors={}
        for index,c in enumerate(candidates):
            try:
                pose=localizer(c,depth,k,transform);valid.append((c,pose));valid_by_index[index]=pose
            except ValueError as e:rejected.append(str(e));errors[index]=str(e)
        result['detections']=[{k:c[k] for k in ['class','confidence','bbox']} for c in candidates]
        result['candidate_count']=len(candidates);result['rejections']=rejected
        if requested=='mustard_bottle' and detector is color_candidates and getattr(localizer,'__name__','')=='localize_supported':
            from .bottle_association import associate_observed_cap
            result.update(associate_observed_cap(candidates,valid_by_index,errors,depth,k,transform))
        if len(valid)>1 or ('component_associations' in result and valid and result['candidate_count']>1):result['status']='AMBIGUOUS_TARGET'
        elif valid:
            c,pose=valid[0];confidence=c['confidence']
            # Partial silhouettes have low fill. Add bounded geometry evidence
            # only after cap-plane/interior and metric cylinder fit all pass.
            # Keep raw detector score visible; this score is not a probability.
            if detector is color_candidates and pose.get('observed_top_cap_valid',False) and pose['height_inferred_from'] in ('observed_top_cap','visible_top','observed_top_cap_and_support') and pose['fit_residual_m']<.003 and pose['surface_points']>=500:
                confidence=max(confidence,.70)
            result.update(pose,success=True,status='OK',detected_class=c['class'],confidence=confidence,detector_confidence=c['confidence'],bbox=c['bbox'])
        elif candidates:result['status']='INVALID_GEOMETRY_OR_DEPTH'
    except ValueError as e:result['status']=str(e)
    result['latency_ms']=(time.perf_counter()-start)*1000
    return result
