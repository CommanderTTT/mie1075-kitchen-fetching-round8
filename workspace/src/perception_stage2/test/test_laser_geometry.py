import numpy as np
from perception_stage2.laser_geometry import ExactSegmentResidual

def test_distances_and_jacobian_against_independent_reference():
    rng=np.random.default_rng(107527)
    for _ in range(40):
        local=rng.uniform(-2,2,(35,2));starts=rng.uniform(-3,3,(12,2));delta=rng.uniform(-1,1,(12,2));lens=np.sum(delta**2,axis=1);q=rng.uniform(-.4,.4,3)
        f=ExactSegmentResidual(local,starts,delta,lens)
        c,s=np.cos(q[2]),np.sin(q[2]);p=local@np.array([[c,s],[-s,c]])+q[:2];d=p[:,None,:]-starts;alpha=np.clip((d*delta).sum(2)/lens,0,1);nearest=starts+alpha[:,:,None]*delta
        reference=np.sqrt(np.min(((p[:,None,:]-nearest)**2).sum(2),axis=1))
        np.testing.assert_allclose(f.residual(q),reference,atol=2e-14)
        step=1e-7;numeric=np.column_stack([(f.residual(q+np.eye(3)[k]*step)-f.residual(q-np.eye(3)[k]*step))/(2*step) for k in range(3)])
        np.testing.assert_allclose(f.jacobian(q),numeric,atol=3e-7)

def test_cache_and_returned_arrays_cannot_corrupt_gradient():
    f=ExactSegmentResidual(np.array([[1.,1.]]),np.array([[0.,0.]]),np.array([[2.,0.]]),np.array([4.]))
    q=np.zeros(3);a=f.jacobian(q);a[:]=0;r=f.residual(q);r[:]=0
    assert f.residual(q)[0]==1 and f.evals==1
    assert f.jacobian(q)[0,1]==1

def test_exact_surface_and_endpoint_are_finite():
    f=ExactSegmentResidual(np.array([[1.,0.],[3.,0.]]),np.array([[0.,0.]]),np.array([[2.,0.]]),np.array([4.]))
    np.testing.assert_allclose(f.residual(np.zeros(3)),[0,1]);assert np.isfinite(f.jacobian(np.zeros(3))).all()
