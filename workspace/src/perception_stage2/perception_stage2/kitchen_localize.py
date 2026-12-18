"""Class-specific supported upright geometry, observations only (no model poses)."""
import numpy as np
from scipy.optimize import least_squares
from .kitchen_registry import OBJECTS,REGISTRY

def localize_supported(candidate,depth,k,transform,*,occupancy_only=False):
    spec=OBJECTS[candidate['class']];mask=candidate['mask']>0
    if mask.shape!=depth.shape:raise ValueError('UNALIGNED_DIMENSIONS')
    yy,xx=np.nonzero(mask&np.isfinite(depth)&(depth>.1)&(depth<3))
    if len(xx)<40:raise ValueError('INSUFFICIENT_KITCHEN_DEPTH')
    fx,fy,cx,cy=k[0],k[4],k[2],k[5]
    if min(fx,fy)<=0:raise ValueError('INVALID_INTRINSICS')
    z=depth[yy,xx];p=np.c_[(xx-cx)*z/fx,(yy-cy)*z/fy,z]@transform[:3,:3].T+transform[:3,3]
    # Verified stationary pickup envelope: map and base_link are z-up with
    # coincident ground planes after the mobile base settles; the0.600m
    # counter plane must ALSO be observed below. This is a support constraint,
    # never a known object XY/spawn coordinate. Other base heights reject.
    support=float(candidate.get('support_z',REGISTRY['support_z_m']))
    lower=support+.015;upper=support+spec['body_height']-.008
    body=p[(p[:,2]>lower)&(p[:,2]<upper)]
    if len(body)<40 or np.ptp(body[:,2])<.035:raise ValueError('BODY_SURFACE_UNOBSERVABLE')
    # Verify actual observed support pixels near and outside coloured object,
    # not merely impose a known vertical coordinate on arbitrary point clouds.
    y0,y1=max(0,int(yy.min())-25),min(depth.shape[0],int(yy.max())+26);x0,x1=max(0,int(xx.min())-25),min(depth.shape[1],int(xx.max())+26)
    gy,gx=np.mgrid[y0:y1,x0:x1];ok=(~mask[gy,gx])&np.isfinite(depth[gy,gx])&(depth[gy,gx]>.1)&(depth[gy,gx]<3);dy,dx=gy[ok],gx[ok];dz=depth[dy,dx];plane=np.c_[(dx-cx)*dz/fx,(dy-cy)*dz/fy,dz]@transform[:3,:3].T+transform[:3,3];support_points=plane[abs(plane[:,2]-support)<.006]
    if len(support_points)<40 or np.ptp(support_points[:,0])<.025 or np.ptp(support_points[:,1])<.025:raise ValueError('SUPPORT_PLANE_NOT_OBSERVED')
    if occupancy_only:
        if spec.get('shape')!='box':
            raise ValueError('OCCUPANCY_ENVELOPE_REQUIRES_CUBOID')
        from .box_occupancy import conservative_box_occupancy
        return conservative_box_occupancy(body,p,transform[:3,3],support,spec,support_points)
    if spec.get('shape')=='box':
        from .tea_geometry import fit_supported_box
        try:
            return fit_supported_box(body,p,transform[:3,3],support,spec,support_points)
        except ValueError as error:
            if str(error) not in {"BOX_WIDE_FACE_EDGES_UNOBSERVABLE", "BOX_PLANE_INSUFFICIENT"}:
                raise
            from .tea_face_pair import InconsistentSecondPlane, fit_face_pair
            try:
                return fit_face_pair(body,p,transform[:3,3],support,spec,support_points)
            except ValueError as pair_error:
                insufficient_second_face = str(pair_error) in {
                    "BOX_SECOND_FACE_UNOBSERVABLE", "BOX_TWO_FACE_DIMENSIONS_UNOBSERVABLE"
                }
                # A dominant first face and a remainder spanning farther than
                # either box face indicate that the second plane is not
                # independently observable. The narrow route still requires
                # the existing measured foreground/background edge witnesses.
                inconsistent_remainder = (
                    isinstance(pair_error, InconsistentSecondPlane)
                    and pair_error.primary_fraction >= .95
                    and pair_error.residual_span_m > max(spec["width"], spec["depth"]) + .005
                )
                if not (insufficient_second_face or inconsistent_remainder):
                    raise
                from .tea_narrow_face import fit_narrow_box
                return fit_narrow_box(body,p,depth,k,transform,support,spec,support_points)
    radius=spec['radius'];view=np.median(body[:,:2],axis=0)-transform[:2,3];view/=max(np.linalg.norm(view),1e-10);initial=np.median(body[:,:2],axis=0)+radius*view
    fit=least_squares(lambda c:np.linalg.norm(body[:,:2]-c,axis=1)-radius,initial,loss='soft_l1',f_scale=.001,max_nfev=60);res=abs(np.linalg.norm(body[:,:2]-fit.x,axis=1)-radius)
    if not fit.success or np.percentile(res,95)>.004 or np.linalg.norm(fit.x-initial)>.04:raise ValueError('KITCHEN_BODY_FIT_REJECTED')
    # Extent/surface evidence must agree with the selected class and plane.
    if np.percentile(p[:,2],95)<support+.45*spec['body_height'] or np.percentile(p[:,2],99)>support+spec['height']+.01:raise ValueError('KITCHEN_CLASS_HEIGHT_REJECTED')
    from .kitchen_cap import observed_cap
    cap=observed_cap(depth,k,transform,fit.x,support,spec)
    observed_support=float(np.median(support_points[:,2]))
    # Known rigid height + directly verified support constrain the upright origin.
    # Cap depth corroborates the class; sensor noise must not place its bottom
    # inside the support. No simulated model pose is used.
    center_z=support+spec['height']/2
    return {'cap_evidence':cap,'position':[float(fit.x[0]),float(fit.x[1]),center_z], 'orientation':[0.,0.,0.,1.], 'orientation_valid':False,'orientation_reason':'upright initial support prior, cylinder yaw unobservable','surface_points':len(body),'visible_height':float(np.ptp(body[:,2])),'fit_residual_m':float(np.median(res)),'observed_top_cap_valid':cap is not None,'observed_support_z':observed_support,'height_inferred_from':'observed_top_cap_and_support' if cap else 'observed_known_support_plane','position_uncertainty_m':.01,'geometry_prior':radius,'support_z':support,'support_points':len(support_points),'object_origin':'geometric bounding-cylinder centre','grasp_center_z_offset':spec['grasp_height_offset'],'bottom_offset_m':-spec['height']/2,'scope':'stationary upright pickup support only; NOT held-pose inference'}
