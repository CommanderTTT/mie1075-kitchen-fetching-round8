"""Predict informative bounded views from competing static-map modes."""
import math

import numpy as np

# Limits stay below the existing clear-corridor precision control speeds.
ACTIONS = (
    ("turn_left", 0., .14),
    ("turn_right", 0., -.14),
)


def plausible_modes(candidates):
    admitted = sorted(
        (row for row in candidates if row["quality"] and row["original_trust_region_interior"]
         and row.get("known_region",True) and row["footprint_safe"] and row["first_hit_consistency"]["passed"]),
        key=lambda row: row["score"],
    )
    return np.asarray([row["pose"] for row in admitted], dtype=float)


def displaced(pose, travel, angle):
    return np.asarray(pose) + np.array([travel * math.cos(pose[2]), travel * math.sin(pose[2]), angle])


def projected_ranges(starts, delta, pose, lidar, angles):
    heading = pose[2]
    origin = pose[:2] + np.array([
        lidar[0] * math.cos(heading) - lidar[1] * math.sin(heading),
        lidar[0] * math.sin(heading) + lidar[1] * math.cos(heading),
    ])
    rays = angles + heading + lidar[2]
    direction = np.c_[np.cos(rays), np.sin(rays)]

    def cross(a, b):
        return a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]

    relative = starts - origin
    denominator = cross(direction[:, None, :], delta[None, :, :])
    available = np.abs(denominator) > 1e-9
    divisor = np.where(available, denominator, 1.)
    ranges = cross(relative, delta)[None, :] / divisor
    fraction = cross(relative[None, :, :], direction[:, None, :]) / divisor
    first = np.where(available & (ranges >= 0.) & (fraction >= 0.) & (fraction <= 1.), ranges, np.inf)
    chosen = np.argmin(first, axis=1)
    axis = np.arange(len(first))
    shortest = first[axis, chosen]
    incidence = np.abs(denominator[axis, chosen]) / np.maximum(np.linalg.norm(delta[chosen], axis=1), 1e-12)
    valid = np.isfinite(shortest) & (shortest > .26) & (shortest < 6.) & (incidence >= .25)
    return shortest, valid


def separating_beams(a, b):
    first, first_valid = a
    second, second_valid = b
    available = first_valid & second_valid
    return int(np.count_nonzero(np.abs(first[available] - second[available]) > .06))


def choose_view(modes, starts, delta, lidar, angles, footprint_safe):
    """Require every plausible mode to permit the complete short swept motion."""
    if len(modes) < 2:
        return None, []
    reference = modes[0]
    alternatives = [mode for mode in modes[1:]
                    if math.dist(reference[:2], mode[:2]) > .025
                    or abs(math.remainder(reference[2] - mode[2], math.tau)) > .03]
    if not alternatives:
        return None, []

    def separation(travel, angle):
        base = projected_ranges(starts, delta, displaced(reference, travel, angle), lidar, angles)
        return [separating_beams(base, projected_ranges(
            starts, delta, displaced(mode, travel, angle), lidar, angles)) for mode in alternatives]

    current = separation(0., 0.)
    results = []
    for name, travel, angle in ACTIONS:
        safe = all(footprint_safe(displaced(mode, travel * fraction, angle * fraction))
                   for mode in modes for fraction in np.linspace(0., 1., 11))
        if not safe:
            results.append(dict(action=name, safe_all_modes=False))
            continue
        predicted = separation(travel, angle)
        results.append(dict(action=name, safe_all_modes=True, travel_m=travel, angle_rad=angle,
                            baseline_separating_beams=current, predicted_separating_beams=predicted,
                            minimum_new_beams=min(predicted)-min(current),
                            total_new_beams=sum(predicted)-sum(current)))
    eligible = [row for row in results if row["safe_all_modes"]
                and row["minimum_new_beams"] >= 3
                and min(row["predicted_separating_beams"]) >= 5]
    selected = max(eligible, key=lambda row: (row["minimum_new_beams"], row["total_new_beams"]),
                   default=None)
    return selected, results
