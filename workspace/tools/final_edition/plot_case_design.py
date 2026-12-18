#!/usr/bin/env python3
"""Draw the pre-test planned starting poses on the known map and pickup table."""
import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np
from PIL import Image
import yaml


def plot(config, design, output):
    plan = json.loads(design.read_text())["cases"]
    calibration = yaml.safe_load(config.read_text())
    map_image = np.asarray(Image.open(config.with_name(calibration["image"])))
    x0, y0, _ = calibration["origin"]
    unit = calibration["resolution"]
    extent = [x0, x0 + map_image.shape[1] * unit, y0, y0 + map_image.shape[0] * unit]
    fig, axes = plt.subplots(1, 2, figsize=(10., 4.3), layout="constrained")
    left, right = axes
    left.imshow(map_image, cmap="gray", extent=extent, alpha=.36)
    left.set(xlim=(-5.2, -2.8), ylim=(-1.4, 1.4), xlabel="Map x (m)", ylabel="Map y (m)",
             title="Planned robot starting poses")
    right.add_patch(Rectangle((4.2, 3.75), .6, .5, facecolor="#dce4e7", edgecolor="#59717b",
                              alpha=.4))
    right.set(xlim=(4.18, 4.82), ylim=(3.73, 4.27), xlabel="World x (m)", ylabel="World y (m)",
              title="Planned pickup positions and yaw")
    colors = {"reference":"#2c3239", "robot_only":"#685a96", "object_only":"#a76039", "combined":"#177083"}
    objects = {"salt_jar":"#9c4880", "mustard_bottle":"#b77414", "tea_box":"#27744a"}
    data = []
    seen_start, seen_objects = set(), set()
    for case in plan:
        family, identity = case["family"], case["scenario_id"]
        x, y, yaw = case["robot_start_map"]
        if (x, y, yaw) not in seen_start:
            left.quiver(x, y, math.cos(yaw) * .20, math.sin(yaw) * .20,
                        angles="xy", scale_units="xy", scale=1, color=colors[family], width=.013)
            seen_start.add((x, y, yaw))
        data.append((identity, family, "mobile_manipulator", x, y, yaw))
        for name, p in case["object_spawn_world"].items():
            x, y, yaw = p[0], p[1], p[5]
            if (name, x, y, yaw) not in seen_objects:
                right.quiver(x, y, math.cos(yaw) * .036, math.sin(yaw) * .036,
                             angles="xy", scale_units="xy", scale=1, color=objects[name], width=.005)
                seen_objects.add((name, x, y, yaw))
            data.append((identity, family, name, x, y, yaw))
    for ax in axes:
        ax.set_aspect("equal")
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(alpha=.2)
    for name in ("reference", "robot_only", "combined"):
        left.plot([], [], color=colors[name], label=name.replace("_", " ").title())
    left.legend(loc="upper left", frameon=False)
    for name, color in objects.items():
        right.plot([], [], color=color, label=name.replace("_", " ").title())
    right.legend(loc="upper left", frameon=False)
    output.mkdir()
    fig.savefig(output / "planned_initial_conditions.png", dpi=300)
    fig.savefig(output / "planned_initial_conditions.pdf")
    with (output / "planned_initial_conditions_source.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("scenario_id", "variation_family", "entity", "x_m", "y_m", "yaw_rad"))
        writer.writerows(data)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", type=Path, required=True)
    parser.add_argument("--design", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    plot(args.map, args.design, args.output)
