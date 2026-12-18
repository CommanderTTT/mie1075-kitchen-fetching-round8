"""Source-time agreement checks for stationary AMCL departure."""
import math

import numpy as np


XY_BOUND_M = 0.040
YAW_BOUND_RAD = 0.060
TF_CLOSURE_M = 0.010
TF_CLOSURE_RAD = 0.015
CONFIRMATIONS = 2


def disagreement(a, b):
    return float(np.linalg.norm(a[:2] - b[:2])), abs(math.remainder(a[2] - b[2], 2 * math.pi))


def assess(expected, measurement, effective, covariance):
    xy, yaw = disagreement(expected, measurement)
    tf_xy, tf_yaw = disagreement(measurement, effective)
    max_variance = (XY_BOUND_M**2, XY_BOUND_M**2, YAW_BOUND_RAD**2)
    if not all(np.isfinite(pose).all() for pose in (expected, measurement, effective)):
        reason = "nonfinite_pose"
    elif not all(math.isfinite(value) and 0 <= value <= limit
                 for value, limit in zip(covariance, max_variance, strict=True)):
        reason = "posterior_covariance"
    elif xy > XY_BOUND_M or yaw > YAW_BOUND_RAD:
        reason = "fit_posterior_disagreement"
    elif tf_xy > TF_CLOSURE_M or tf_yaw > TF_CLOSURE_RAD:
        reason = "effective_tf_disagreement"
    else:
        reason = "consistent_measurement"
    return dict(xy_disagreement_m=xy, yaw_disagreement_rad=yaw,
                tf_closure_m=tf_xy, tf_closure_rad=tf_yaw,
                accepted=reason == "consistent_measurement", confirmation_reason=reason)
