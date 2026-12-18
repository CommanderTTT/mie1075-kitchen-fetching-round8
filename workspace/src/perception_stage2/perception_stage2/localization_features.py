"""Versioned runtime-compatible features built from laser, map and robot TF."""
import math

import numpy as np
from scipy.optimize import least_squares

FIELDS = (
    "residual_median_m", "residual_p90_m", "inlier_fraction", "valid_fraction",
    "span_rad", "scan_age_s", "local_fit_shift_m", "local_fit_yaw_shift_rad",
    "residual_median_improvement_m", "is_pickup_dock", "is_delivery_dock",
)


def segments_from_boxes(boxes):
    result = []
    for box in boxes:
        x, y, z = box["center"]
        sx, sy, sz = box["size"]
        if z - sz / 2 <= .352 <= z + sz / 2:
            bounds = np.array([[-1., -1.], [1., -1.], [1., 1.], [-1., 1.]])
            corners = bounds * [sx / 2, sy / 2] + [x, y]
            result.extend(np.stack((corners, np.roll(corners, -1, axis=0)), axis=1))
    return np.asarray(result)


def features(ranges, angle_min, angle_increment, sensor_pose, estimate, segments, age, stage):
    from perception_stage2.laser_geometry import ExactSegmentResidual

    ranges = np.asarray(ranges, dtype=float)
    estimate = np.asarray(estimate, dtype=float)
    indices = np.flatnonzero(np.isfinite(ranges) & (ranges > .26) & (ranges < 6.))
    sampled = indices[::3]
    if len(sampled) < 40 or not -.02 <= age < .5:
        raise ValueError("Insufficient coverage or stale laser observation")
    a = angle_min + sampled * angle_increment + sensor_pose[2]
    points = np.c_[ranges[sampled] * np.cos(a), ranges[sampled] * np.sin(a)] + sensor_pose[:2]
    starts = segments[:, 0]
    delta = segments[:, 1] - starts
    residual = ExactSegmentResidual(points, starts, delta, np.sum(delta**2, axis=1))
    before = residual.residual(estimate)
    bounds = [.12, .12, .12]
    fitted = least_squares(
        residual.residual, estimate, jac=residual.jacobian,
        bounds=(estimate - bounds, estimate + bounds), loss="soft_l1", f_scale=.025, max_nfev=24,
    )
    if not np.isfinite(fitted.x).all():
        raise ValueError("Local fit returned non-finite pose")
    residual_median = float(np.median(before))
    values = (
        residual_median, float(np.percentile(before, 90)), float(np.mean(before < .03)),
        len(indices) / len(ranges), abs(angle_increment) * (indices[-1] - indices[0]),
        age, float(np.linalg.norm(fitted.x[:2] - estimate[:2])),
        abs(math.remainder(fitted.x[2] - estimate[2], math.tau)),
        residual_median - float(np.median(residual.residual(fitted.x))),
        int(stage == "PRECISION_PICKUP"), int(stage == "PRECISION_DOCK"),
    )
    return dict(zip(FIELDS, values))
