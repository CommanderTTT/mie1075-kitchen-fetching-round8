"""Experimental calibrated finite-cylinder silhouette fit. No truth/state inputs.

Diagnostic only: occlusion and mono ambiguity prevent an execution guarantee.
Known radius/length are physical priors, camera extrinsics are fixed calibration.
"""
import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
import time


def fit_cylinder(image, k, world_from_optical, radius=.03, height=.4):
    begin=time.perf_counter();K=np.asarray(k,float).reshape(3,3);T=np.asarray(world_from_optical,float)
    mask=cv2.inRange(cv2.cvtColor(image,cv2.COLOR_BGR2HSV),(18,80,70),(42,255,255))
    contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)
    if not contours:return {'valid':False,'reason':'NO_YELLOW_PIXELS'}
    contours=sorted(contours,key=cv2.contourArea,reverse=True)
    components=[c for c in contours if cv2.contourArea(c)>20]
    c=np.concatenate(components);hull=cv2.convexHull(c).reshape(-1,2).astype(float)
    if cv2.contourArea(c)<100:return {'valid':False,'reason':'INSUFFICIENT_PIXELS'}
    if np.any(hull.min(0)<3) or hull[:,0].max()>image.shape[1]-4 or hull[:,1].max()>image.shape[0]-4:return {'valid':False,'reason':'IMAGE_TRUNCATED'}
    # Fixed-size contour samples keep least-squares residual dimension stable.
    obs=hull[np.linspace(0,len(hull)-1,64,dtype=int)]
    angle=np.linspace(0,2*np.pi,64,endpoint=False)
    local=np.vstack([np.c_[radius*np.cos(angle),radius*np.sin(angle),np.full(64,z)] for z in [-height/2,height/2]])
    def projected(q):
        rot=Rotation.from_rotvec([q[3],q[4],0.]).as_matrix();world=local@rot.T+q[:3];cam=(world-T[:3,3])@T[:3,:3]
        if cam[:,2].min()<=.05:return None
        uv=cam@K.T;uv=uv[:,:2]/uv[:,2,None]
        return cv2.convexHull(uv.astype(np.float32)).reshape(-1,2).astype(float)
    def residual(q):
        p=projected(q)
        if p is None:return np.full(64,1000.)
        a=p;b=np.roll(p,-1,axis=0);v=b-a;w=obs[:,None,:]-a[None,:,:]
        alpha=np.clip(np.einsum('nij,ij->ni',w,v)/np.maximum(1e-10,(v*v).sum(1)),0,1)
        distances=np.linalg.norm(w-alpha[:,:,None]*v,axis=2)
        return distances.min(1)
    rect=cv2.minAreaRect(c);minor=max(3,min(rect[1]));z0=K[0,0]*radius*2/minor;uv=np.mean(hull,axis=0);ray=np.linalg.inv(K)@np.r_[uv,1.]
    fits=[]
    for factor in [.8,1.,1.2]:
        seed=np.r_[T[:3,:3]@(ray*z0*factor)+T[:3,3],0.,0.]
        f=least_squares(residual,seed,diff_step=1e-4,max_nfev=100,loss='soft_l1',f_scale=1.,bounds=([-20,-20,-2,-.7,-.7],[20,20,5,.7,.7]))
        fits.append(f)
    f=min(fits,key=lambda f:float(np.mean(residual(f.x)**2)));p=projected(f.x);render=np.zeros(mask.shape,np.uint8);cv2.fillConvexPoly(render,np.rint(p).astype(np.int32),255)
    inter=np.count_nonzero((render>0)&(mask>0));union=np.count_nonzero((render>0)|(mask>0));sv=np.linalg.svd(f.jac,compute_uv=False);axis=Rotation.from_rotvec([f.x[3],f.x[4],0.]).apply([0,0,1.]);r=residual(f.x)
    return {'valid':True,'diagnostic_only':True,'execution_valid':False,'position_world':f.x[:3].tolist(),'axis_world':axis.tolist(),'tilt_deg':float(np.degrees(np.arccos(np.clip(axis[2],-1,1)))),'contour_rms_px':float(np.sqrt(np.mean(r*r))),'contour_p95_px':float(np.percentile(r,95)),'mask_iou':inter/union,'jacobian_singular_values':sv.tolist(),'yellow_components':len(components),'hull_fill':np.count_nonzero(mask)/cv2.contourArea(hull.astype(np.float32)),'elapsed_ms':(time.perf_counter()-begin)*1000,'reason':'Finite metric silhouette fit; no calibrated error or occlusion guarantee','projected_hull':p.tolist()}
