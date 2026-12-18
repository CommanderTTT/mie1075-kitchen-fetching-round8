"""Conservative pickup collision envelope from an observed upright cuboid face."""
import numpy as np
from .tea_face_pair import find_plane


def conservative_box_occupancy(body, points, camera, support, spec, support_points):
    xy = body[:, :2]
    center, normal, inliers = find_plane(xy, 107530)
    if np.count_nonzero(inliers) < max(60, .70*len(xy)):
        raise ValueError("BOX_OCCUPANCY_FACE_UNSUPPORTED")
    if np.dot(normal, camera[:2]-center) < 0.:
        normal = -normal
    tangent = np.array([normal[1], -normal[0]])
    if np.dot(normal, camera[:2]-center) < .05:
        raise ValueError("BOX_OCCUPANCY_FACE_GRAZING")
    distances = xy[inliers] @ tangent
    lower, upper = np.percentile(distances, [1,99])
    span = float(upper-lower)
    if span < .025 or np.ptp(body[inliers,2]) < .050:
        raise ValueError("BOX_OCCUPANCY_VISIBLE_EXTENT_TOO_SMALL")
    width, depth = spec["width"], spec["depth"]
    options = [(across, behind) for across, behind in ((width,depth),(depth,width))
               if span <= across+.003]
    if not options:
        raise ValueError("BOX_OCCUPANCY_DIMENSION_MISMATCH")
    upper_z = float(np.percentile(points[:,2],99))
    if upper_z > support+spec["height"]+.008 or upper_z < support+spec["height"]*.50:
        raise ValueError("BOX_OCCUPANCY_HEIGHT_MISMATCH")
    front = float(np.median(xy[inliers] @ normal))
    # A width across the observed plane can shift tangentially when an edge is
    # cropped. Cover every location of the cuboid that contains the observed
    # tangent interval, allowing both face assignments. Add calibration padding.
    pad = .006
    across = max(a for a,_ in options)
    behind = max(b for _,b in options)
    front_lo, front_hi = front-behind-pad, front+pad
    tangent_lo, tangent_hi = upper-across-pad, lower+across+pad
    center = (tangent_lo+tangent_hi)/2*tangent+(front_lo+front_hi)/2*normal
    yaw=float(np.arctan2(tangent[1],tangent[0]))
    return dict(
        position=[float(center[0]),float(center[1]),support+spec["height"]/2],
        orientation=[0.,0.,float(np.sin(yaw/2)),float(np.cos(yaw/2))],
        orientation_valid=False,
        observed_top_cap_valid=False,
        height_inferred_from="known cuboid height and observed support plane",
        collision_envelope_dimensions=[float(tangent_hi-tangent_lo),float(front_hi-front_lo),
                                      spec["height"]+.004],
        collision_envelope_only=True,
        observed_face_span_m=span,
        surface_points=int(np.count_nonzero(inliers)),
        support_z=support,
        support_points=len(support_points),
        orientation_reason="collision volume covers possible occupied boxes; orientation is not a grasp measurement",
    )
