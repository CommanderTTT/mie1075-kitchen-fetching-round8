"""Exact piecewise Jacobian for point-to-segment laser/map registration.

No altered observations, seeds, robust loss, bounds or fit acceptance criteria.
Nearest-segment ties/zero distance remain nondifferentiable as in the original.
"""
import numpy as np
class ExactSegmentResidual:
 def __init__(self,local,starts,delta,lens):self.local=local;self.starts=starts;self.delta=delta;self.lens=lens;self.q=None;self.evals=0
 def update(self,q):
  if self.q is not None and np.array_equal(q,self.q):return
  self.q=np.array(q).copy();self.evals+=1;c,s=np.cos(q[2]),np.sin(q[2]);x,y=self.local.T;p=np.c_[c*x-s*y+q[0],s*x+c*y+q[1]];d=p[:,None,:]-self.starts[None,:,:];alpha=np.clip(np.sum(d*self.delta[None,:,:],axis=2)/self.lens,0,1);v=d-alpha[:,:,None]*self.delta[None,:,:];sq=(v*v).sum(2);i=np.argmin(sq,axis=1);chosen=v[np.arange(len(p)),i];self.r=np.sqrt(sq[np.arange(len(p)),i]);unit=chosen/np.maximum(self.r[:,None],1e-12);dyaw=np.c_[-s*x-c*y,c*x-s*y];self.j=np.c_[unit,np.sum(unit*dyaw,axis=1)]
 def residual(self,q):self.update(q);return self.r.copy()
 def jacobian(self,q):self.update(q);return self.j.copy()
