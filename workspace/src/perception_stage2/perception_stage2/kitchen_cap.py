"""Verify a fully observed class cap; never fill unobserved lateral geometry."""
import cv2,numpy as np
from scipy.optimize import least_squares

def observed_cap(depth,k,transform,xy,support,spec):
    cap=spec['parts'][-1];radius=float(cap['radius']);expected=support+spec['height'];center=np.array([*xy,expected]);camera=transform[:3,:3].T@(center-transform[:3,3])
    if camera[2]<=.1:return None
    u=k[0]*camera[0]/camera[2]+k[2];v=k[4]*camera[1]/camera[2]+k[5];span=max(k[0],k[4])*radius/camera[2]*1.5+5
    x0,x1=int(u-span),int(u+span+1);y0,y1=int(v-span),int(v+span+1)
    if x0<2 or y0<2 or x1>depth.shape[1]-2 or y1>depth.shape[0]-2:return None
    yy,xx=np.mgrid[y0:y1,x0:x1];z=depth[yy,xx];valid=np.isfinite(z)&(z>.1)&(z<3);x,y,d=xx[valid],yy[valid],z[valid];p=np.c_[(x-k[2])*d/k[0],(y-k[5])*d/k[4],d]@transform[:3,:3].T+transform[:3,3]
    p=p[(abs(p[:,2]-expected)<.006)&(np.linalg.norm(p[:,:2]-xy,axis=1)<radius+.006)]
    if len(p)<80:return None
    top=float(np.percentile(p[:,2],98));p=p[abs(p[:,2]-top)<.002]
    if len(p)<80:return None
    cov=np.cov(p.T);eig,basis=np.linalg.eigh(cov);normal=basis[:,0]
    if abs(normal[2])<np.cos(np.deg2rad(8)) or np.sqrt(max(eig[0],0))>.0015:return None
    hull=cv2.convexHull(p[:,:2].astype(np.float32)).reshape(-1,2);area=cv2.contourArea(hull.astype(np.float32));coverage=area/(np.pi*radius*radius)
    if not .85<=coverage<=1.12:return None
    fit=least_squares(lambda c:np.linalg.norm(hull-c,axis=1)-radius,np.mean(hull,axis=0),max_nfev=40);res=abs(np.linalg.norm(hull-fit.x,axis=1)-radius);angles=np.sort(np.arctan2(hull[:,1]-fit.x[1],hull[:,0]-fit.x[0]));maxgap=np.max(np.diff(np.r_[angles,angles[0]+2*np.pi]))
    if not fit.success or np.percentile(res,95)>.003 or np.linalg.norm(fit.x-xy)>.004 or maxgap>np.pi/2:return None
    z=float(np.median(p[:,2]));return {'top_z':z,'points':len(p),'coverage':float(coverage),'radius_m':radius,'normal_abs_z':float(abs(normal[2])),'boundary_residual_p95_m':float(np.percentile(res,95))}
