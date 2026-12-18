"""Unchanged analytic surface routine from original taskview label policy; labels only."""
import numpy as np
def render_depth(d,o,kind,dims):
 if kind=='blue_box':
  half=np.array(dims)/2;inv=np.divide(1.,d,out=np.full_like(d,np.inf),where=abs(d)>1e-10);t0=(-half-o)*inv;t1=(half-o)*inv;near=np.max(np.minimum(t0,t1),axis=1);far=np.min(np.maximum(t0,t1),axis=1);return np.where((far>=near)&(near>.1),near,np.inf)
 radius,height=dims;aa=d[:,0]**2+d[:,1]**2;bb=2*(d[:,0]*o[0]+d[:,1]*o[1]);cc=o[0]**2+o[1]**2-radius**2;disc=bb*bb-4*aa*cc;result=np.full(len(d),np.inf)
 for sign in [-1,1]:
  t=(-bb+sign*np.sqrt(np.maximum(disc,0)))/np.maximum(2*aa,1e-20);z=o[2]+t*d[:,2];valid=(disc>=0)&(t>.1)&(abs(z)<=height/2);result=np.minimum(result,np.where(valid,t,np.inf))
 for cap in [-height/2,height/2]:
  t=np.divide(cap-o[2],d[:,2],out=np.full(len(d),np.inf),where=abs(d[:,2])>1e-10);x=o[0]+t*d[:,0];y=o[1]+t*d[:,1];valid=(t>.1)&(x*x+y*y<=radius*radius);result=np.minimum(result,np.where(valid,t,np.inf))
 return result
