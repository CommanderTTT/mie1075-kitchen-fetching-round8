"""Recover a narrow face only when observed depth witnesses both exposed edges."""
import numpy as np
from .tea_face_pair import find_plane


def depths_at(world_points, depth, k, transform):
    camera = (world_points-transform[:3,3]) @ transform[:3,:3]
    if np.any(camera[:,2]<=.1):
        raise ValueError("BOX_NARROW_EDGE_BEHIND_CAMERA")
    u=np.rint(k[0]*camera[:,0]/camera[:,2]+k[2]).astype(int)
    v=np.rint(k[4]*camera[:,1]/camera[:,2]+k[5]).astype(int)
    valid=(u>=0)&(u<depth.shape[1])&(v>=0)&(v<depth.shape[0])
    observed=np.full(len(u),np.nan)
    observed[valid]=depth[v[valid],u[valid]]
    return observed,camera[:,2]


def fit_narrow_box(body, points, depth, k, transform, support, spec, support_points):
    xy=body[:,:2]
    center,normal,inliers=find_plane(xy,107531)
    if np.count_nonzero(inliers)<max(60,.80*len(body)):
        raise ValueError("BOX_NARROW_FACE_SUPPORT")
    camera=transform[:3,3]
    view=camera[:2]-center
    if np.dot(normal,view)<0.:
        normal=-normal
    if np.dot(normal,view)<.89*np.linalg.norm(view):
        raise ValueError("BOX_NARROW_FACE_VIEW_ANGLE")
    tangent=np.array([normal[1],-normal[0]])
    q=xy[inliers]@tangent
    front=float(np.median(xy[inliers]@normal))
    low,high=np.percentile(q,[1,99])
    span=float(high-low)
    if not .87*spec["depth"]<=span<=1.06*spec["depth"]:
        raise ValueError("BOX_NARROW_FACE_EDGE_SPAN")
    z0,z1=np.percentile(body[inliers,2],[20,80])
    if z1-z0<.035 or np.percentile(points[:,2],99)>support+spec["height"]+.01:
        raise ValueError("BOX_NARROW_FACE_VERTICAL_EXTENT")
    heights=np.linspace(z0,z1,9)
    inner_points=[]
    outer_points=[]
    for edge,sign in ((low,-1),(high,1)):
        inner=np.outer(np.full(heights.size,edge-sign*.004),tangent)+front*normal
        outer=np.outer(np.full(heights.size,edge+sign*.005),tangent)+front*normal
        inner_points.append(np.column_stack((inner,heights)))
        outer_points.append(np.column_stack((outer,heights)))
    for inner,outer in zip(inner_points,outer_points):
        measured_inner, expected_inner=depths_at(inner,depth,k,transform)
        measured_outer,expected_outer=depths_at(outer,depth,k,transform)
        inner_witness=np.isfinite(measured_inner)&(abs(measured_inner-expected_inner)<.0035)
        # A sufficiently farther return supports a real visible depth edge.
        # A nearer return indicates occlusion and cannot establish an edge.
        outer_witness=np.isfinite(measured_outer)&(measured_outer>.1)&(measured_outer<3)&(
            measured_outer-expected_outer>.012)
        if not np.count_nonzero(inner_witness&outer_witness)>=6:
            raise ValueError("BOX_NARROW_EDGE_WITNESS_UNAVAILABLE")
    location=(low+high)/2*tangent+(front-spec["width"]/2)*normal
    yaw=(np.arctan2(normal[1],normal[0])+np.pi/2)%np.pi-np.pi/2
    return dict(position=[float(location[0]),float(location[1]),support+spec["height"]/2],
                orientation=[0.,0.,float(np.sin(yaw/2)),float(np.cos(yaw/2))],
                orientation_valid=True, orientation_reason="observed narrow face with two exposed depth edges",
                observed_top_cap_valid=False,
                height_inferred_from="known cuboid dimensions and verified support",
                position_uncertainty_m=.01,yaw_uncertainty_rad=.07,
                known_width_m=spec["width"],known_depth_m=spec["depth"],
                observed_face_span_m=span, fit_residual_m=float(np.median(abs(xy[inliers]@normal-front))),
                surface_points=int(np.count_nonzero(inliers)), visible_height=float(np.ptp(body[:,2])),
                support_z=support,support_points=len(support_points),
                object_origin="cuboid geometric centre",bottom_offset_m=-spec["height"]/2,
                grasp_center_z_offset=spec["grasp_height_offset"],
                scope="stationary upright narrow pickup face with measured outer depth edges")
