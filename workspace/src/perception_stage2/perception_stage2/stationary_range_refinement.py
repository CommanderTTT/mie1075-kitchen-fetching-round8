"""Use corroborating stationary scans to refine ambiguous counter proposals."""
import math
import time

import numpy as np
from scipy.optimize import least_squares

from .counter_proposal_retry import coherent
from .laser_geometry import ExactSegmentResidual
from .visible_laser_geometry import first_hit_consistency


def relative_pose(pose, first_odom, last_odom):
    """Propagate one map estimate by the measured relative odometry."""
    heading = pose[2] - first_odom[2]
    c, s = math.cos(heading), math.sin(heading)
    x, y = last_odom[:2] - first_odom[:2]
    yaw = math.remainder(last_odom[2] - first_odom[2], math.tau)
    return pose + np.array([c * x - s * y, s * x + c * y, yaw])


class FirstHitRanges:
    def __init__(self, points, starts, delta, laser_origin):
        self.origin = laser_origin
        self.starts = starts
        self.delta = delta
        self.length = np.maximum(np.linalg.norm(delta, axis=1), 1e-12)
        rays = points - laser_origin
        self.observed = np.linalg.norm(rays, axis=1)
        self.unit = rays / np.maximum(self.observed[:, None], 1e-12)

    @staticmethod
    def cross(a, b):
        return a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]

    def errors(self, pose):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        rot = np.array([[c, s], [-s, c]])
        directions = self.unit @ rot
        relative = self.starts - (self.origin @ rot + pose[:2])
        denominator = self.cross(directions[:, None, :], self.delta[None, :, :])
        valid = np.abs(denominator) > 1e-9
        divisor = np.where(valid, denominator, 1.)
        distance = self.cross(relative, self.delta)[None, :] / divisor
        fraction = self.cross(relative[None, :, :], directions[:, None, :]) / divisor
        visible = valid & (distance >= 0.) & (fraction >= 0.) & (fraction <= 1.)
        hits = np.where(visible, distance, np.inf)
        nearest = np.argmin(hits, axis=1)
        ray = np.arange(len(nearest))
        incidence = np.maximum(np.abs(denominator[ray, nearest]) / self.length[nearest], .25)
        return np.clip((hits[ray, nearest] - self.observed) * incidence, -.20, .20)


def refine_stationary_ranges(scans, first_odom, modes, starts, delta, lengths, footprint_safe,
                             seconds=8.):
    """Return a refined prior only when every distinct seed corroborates it."""
    seeds = []
    for mode in modes:
        if not any(coherent(mode, seed) for seed in seeds):
            seeds.append(np.asarray(mode))
    if not 2 <= len(seeds) <= 4:
        return None, dict(reason="requires two to four distinct admissible modes", accepted=False)
    initial = seeds[0]
    center = np.mean(np.asarray(seeds), axis=0)
    center[2] = initial[2] + np.mean([math.remainder(seed[2]-initial[2],math.tau) for seed in seeds])
    seeds.append(center)
    bounds = np.array([.10, .12, .065])
    metrics = [FirstHitRanges(row["points"], starts, delta, row["laser_origin"]) for row in scans]
    nearest = [ExactSegmentResidual(row["points"], starts, delta, lengths) for row in scans]
    begin = time.monotonic()

    def residual(pose):
        if time.monotonic() - begin > seconds:
            raise ValueError("first-visible range refinement wall deadline")
        return np.concatenate([
            metric.errors(relative_pose(pose, first_odom, scan["odom"]))
            for metric, scan in zip(metrics, scans, strict=True)
        ])

    attempts = []
    for seed in seeds:
        fit = least_squares(residual, seed, bounds=(seed-bounds, seed+bounds),
                            loss="soft_l1", f_scale=.012, max_nfev=35)
        q = fit.x
        checks = []
        for scan, closest in zip(scans, nearest, strict=True):
            at_source = relative_pose(q, first_odom, scan["odom"])
            errors = closest.residual(at_source)
            first_hit = first_hit_consistency(scan["points"], starts, delta, at_source,
                                              scan["laser_origin"])
            checks.append(dict(source_sim_s=scan["source_sim_s"], pose=at_source.tolist(),
                               median_error_m=float(np.median(errors)),
                               inlier_fraction=float(np.mean(errors < .030)),
                               first_hit=first_hit, footprint_safe=bool(footprint_safe(at_source))))
        accepted = (fit.success and np.all(np.abs(q-seed) <= bounds*.98)
                    and all(row["median_error_m"] <= .012 and row["inlier_fraction"] >= .95
                            and row["first_hit"]["passed"] and row["footprint_safe"] for row in checks))
        attempts.append(dict(seed=seed.tolist(), pose=q.tolist(), converged=bool(fit.success),
                             evaluated_steps=fit.nfev, cost=float(fit.cost), checks=checks,
                             accepted=bool(accepted)))
    best = min(attempts, key=lambda row: row["cost"])
    agreement = all(row["accepted"] and coherent(row["pose"], best["pose"]) for row in attempts)
    return np.asarray(best["pose"]) if agreement else None, dict(
        accepted=agreement, attempts=attempts, wall_s=time.monotonic() - begin,
        source_sim_s=[row["source_sim_s"] for row in scans],
        selected_at_origin=best["pose"] if agreement else None,
        reason=None if agreement else "first-visible refinements failed strict agreement")
