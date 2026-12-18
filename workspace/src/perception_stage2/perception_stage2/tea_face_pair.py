"""Conservative two-face box recovery for a narrow or oblique tea observation."""
import numpy as np


class InconsistentSecondPlane(ValueError):
    def __init__(self, primary_fraction, residual_span_m):
        super().__init__("BOX_TWO_NORMALS_NOT_ORTHOGONAL")
        self.primary_fraction = primary_fraction
        self.residual_span_m = residual_span_m


def find_plane(points, seed):
    step = max(1, len(points) // 2500)
    sample = points[::step]
    rng = np.random.default_rng(seed)
    pairs = rng.integers(0, len(sample), (128, 2))
    directions = sample[pairs[:, 1]] - sample[pairs[:, 0]]
    lengths = np.linalg.norm(directions, axis=1)
    plausible = lengths > .012
    if not plausible.any():
        raise ValueError("BOX_FACE_TANGENT_UNOBSERVABLE")
    tangent = directions[plausible] / lengths[plausible, None]
    normal = np.column_stack([-tangent[:, 1], tangent[:, 0]])
    offsets = np.einsum("ij,ij->i", normal, sample[pairs[plausible, 0]])
    best = int(np.argmax(np.sum(abs(sample @ normal.T - offsets) < .0015, axis=0)))
    support = abs(points @ normal[best] - offsets[best]) < .002
    selection = points[support]
    if len(selection) < 40:
        raise ValueError("BOX_FACE_PLANE_TOO_FEW_POINTS")
    center = selection.mean(axis=0)
    eigenvalues, vectors = np.linalg.eigh(np.cov(selection.T))
    if eigenvalues[0] > .002**2:
        raise ValueError("BOX_FACE_NONPLANAR")
    return (center, vectors[:, 0], support)


def fit_face_pair(body, points, camera, support, spec, support_points):
    xy = body[:, :2]
    center_a, normal_a, supports_a = find_plane(xy, 107528)
    if np.count_nonzero(~supports_a) < 40:
        raise ValueError("BOX_SECOND_FACE_UNOBSERVABLE")
    alternatives = xy[~supports_a]
    center_b, normal_b, supports_b = find_plane(alternatives, 107529)
    if abs(np.dot(normal_a, normal_b)) > .12:
        tangent_b = np.array([-normal_b[1], normal_b[0]])
        span = np.ptp(alternatives[supports_b] @ tangent_b)
        raise InconsistentSecondPlane(float(np.mean(supports_a)), float(span))
    if np.dot(normal_a, camera[:2] - center_a) < 0.:
        normal_a = -normal_a
    normal_b = np.array([-normal_a[1], normal_a[0]])
    if np.dot(normal_b, camera[:2] - center_b) < 0.:
        normal_b = -normal_b
    front_a = float(np.median(xy[supports_a] @ normal_a))
    front_b = float(np.median(alternatives[supports_b] @ normal_b))
    face_a = xy[supports_a] @ normal_b
    face_b = alternatives[supports_b] @ normal_a
    span_a = front_b - np.percentile(face_a, 1.)
    span_b = front_a - np.percentile(face_b, 1.)
    # With both visible faces, each far tangent edge should terminate at the
    # corresponding known dimension measured from the shared convex corner.
    width, depth = spec["width"], spec["depth"]
    dimensions = [(d_a, d_b) for d_a, d_b in ((width, depth), (depth, width))
                  if abs(span_a - d_a) < .0035 and abs(span_b - d_b) < .0035]
    if len(dimensions) != 1:
        raise ValueError("BOX_TWO_FACE_DIMENSIONS_UNOBSERVABLE")
    span_a_dim, span_b_dim = dimensions[0]
    center = (front_a - span_b_dim / 2) * normal_a + (front_b - span_a_dim / 2) * normal_b
    residual = np.minimum(abs(xy @ normal_a - front_a), abs(xy @ normal_b - front_b))
    if np.percentile(residual, 95) > .003:
        raise ValueError("BOX_PAIR_RESIDUAL")
    if np.percentile(points[:, 2], 99) > support + spec["height"] + .01:
        raise ValueError("BOX_HEIGHT_MISMATCH")
    axis = normal_b if span_a_dim == width else normal_a
    yaw = (np.arctan2(axis[1], axis[0]) + np.pi / 2) % np.pi - np.pi / 2
    return dict(
        observed_top_cap_valid=False, height_inferred_from="known_cuboid_dimensions_and_observed_support",
        position=[float(center[0]), float(center[1]), support + spec["height"] / 2],
        orientation=[0., 0., float(np.sin(yaw / 2)), float(np.cos(yaw / 2))],
        orientation_valid=True, orientation_reason="two observed orthogonal vertical faces and outer edges",
        position_uncertainty_m=.01, yaw_uncertainty_rad=.06, known_width_m=width, known_depth_m=depth,
        observed_face_span_m=float(span_a), second_observed_face_span_m=float(span_b),
        fit_residual_m=float(np.median(residual)), surface_points=len(body),
        visible_height=float(np.ptp(body[:, 2])), support_z=support, support_points=len(support_points),
        object_origin="cuboid geometric centre", bottom_offset_m=-spec["height"] / 2,
        grasp_center_z_offset=spec["grasp_height_offset"],
        scope="stationary upright two-face pickup only",
    )
