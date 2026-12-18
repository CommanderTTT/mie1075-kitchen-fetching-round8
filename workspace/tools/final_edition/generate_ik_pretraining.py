#!/usr/bin/env python3
"""Generate offline UR5e joint-limited IK labels for the two ranking modules."""
import argparse
import csv
import json
import math
from pathlib import Path
import random
import xml.etree.ElementTree as ET

import numpy as np
import PyKDL as kdl

ROOT = Path(__file__).resolve().parents[2]
SEED_A = [-2.80, -2.18, -1.23, -2.87, -1.35, -math.pi / 2]
SEED_B = [-2.73, -1.84, -1.73, -2.71, -1.29, -math.pi / 2]
OBSERVATION_JOINTS = [-2.331879, -2.865288, 1.990366, 3.3165143071795864, .611082, 1.570796]
CLASSES = ("salt_jar", "mustard_bottle", "tea_box")
LABEL_DEFINITION = "Joint-limited offline KDL IK for grasp, connected seeded pregrasp and lift poses; no collision or execution label."


def joint_array(q):
    out = kdl.JntArray(len(q))
    for i, value in enumerate(q):
        out[i] = float(value)
    return out


def origin(node):
    if node is None:
        return kdl.Frame()
    rpy = list(map(float, node.get("rpy", "0 0 0").split()))
    xyz = list(map(float, node.get("xyz", "0 0 0").split()))
    return kdl.Frame(kdl.Rotation.RPY(*rpy), kdl.Vector(*xyz))


def chain_from_file(urdf):
    robot = ET.parse(urdf)
    joints = {j.find("child").get("link"): j for j in robot.getroot().findall("joint")}
    chain_nodes = []
    link = "ur5e_tool0"
    while link != "base_link":
        joint = joints[link]
        chain_nodes.append(joint)
        link = joint.find("parent").get("link")
    chain, q_min, q_max, names = kdl.Chain(), [], [], []
    for j in reversed(chain_nodes):
        frame = origin(j.find("origin"))
        name = j.get("name")
        if j.get("type") == "fixed":
            converted = kdl.Joint(name, kdl.Joint.Fixed)
        elif j.get("type") == "revolute":
            axis = kdl.Vector(*map(float, j.find("axis").get("xyz").split()))
            converted = kdl.Joint(name, frame.p, frame.M * axis, kdl.Joint.RotAxis)
            limits = j.find("limit")
            q_min.append(float(limits.get("lower")))
            q_max.append(float(limits.get("upper")))
            names.append(name)
        else:
            raise ValueError(f"Unsupported arm joint: {name}")
        chain.addSegment(kdl.Segment(j.find("child").get("link"), converted, frame))
    if chain.getNrOfJoints() != 6 or len(names) != 6:
        raise ValueError("Expected a six-axis arm")
    return chain, np.asarray(q_min), np.asarray(q_max), names


def goals(target, approach_yaw, group_yaw, height):
    q = np.sqrt(.5)
    local_yaw = math.remainder(approach_yaw - group_yaw, math.tau)
    half = local_yaw / 2
    r = kdl.Rotation.Quaternion(-q * math.sin(half), q * math.cos(half),
                                q * math.sin(half), q * math.cos(half))
    return [kdl.Frame(r, kdl.Vector(
        target[0] - back * math.cos(local_yaw), target[1] - back * math.sin(local_yaw),
        target[2] + height + up))
        for back, up in ((.055, 0.), (.20, 0.), (.055, .15))]


def checked_ik(solver, fk_solver, poses, seed):
    initial = joint_array(seed)
    for pose in poses:
        solution = kdl.JntArray(len(seed))
        if solver.CartToJnt(initial, pose, solution) < 0:
            return False
        calculated = kdl.Frame()
        if fk_solver.JntToCart(solution, calculated) < 0:
            return False
        delta = kdl.diff(calculated, pose)
        if delta.vel.Norm() > .001 or delta.rot.Norm() > .003:
            return False
        initial = solution
    return True


def local_coordinates(base, object_pose):
    x, y, z = object_pose[:3]
    dx, dy = x - base[0], y - base[1]
    c, s = math.cos(base[2]), math.sin(base[2])
    return np.array([c * dx + s * dy, -s * dx + c * dy, z])


def class_features(cls):
    return dict(is_salt=int(cls == "salt_jar"), is_mustard=int(cls == "mustard_bottle"),
                is_tea=int(cls == "tea_box"))


def grasp_state(cls, target, base, object_pose, seed):
    approach = base[2] if cls != "tea_box" else (
        base[2] + math.remainder(object_pose[5] + math.pi / 2 - base[2], math.pi))
    distances = np.remainder(np.asarray(seed) - OBSERVATION_JOINTS + math.pi, math.tau) - math.pi
    return approach, dict(
        target_forward_m=target[0], target_left_m=target[1], target_height_m=target[2],
        approach_relative_yaw_rad=math.remainder(approach - base[2], math.tau),
        **class_features(cls), seed_joint_travel_rad=float(np.linalg.norm(distances)),
        seed_wrist_1_rad=seed[3], seed_wrist_2_rad=seed[4], seed_elbow_rad=seed[2],
    )


def generate(urdf, output, seed, count):
    flags = list(range(count))
    rng = random.Random(seed)
    rng.shuffle(flags)
    hold = max(3, count // 5)
    splits = {index: ("test" if i < hold else "validation" if i < 2 * hold else "train")
              for i, index in enumerate(flags)}
    chain, q_min, q_max, names = chain_from_file(urdf)
    fk_solver = kdl.ChainFkSolverPos_recursive(chain)
    vel_solver = kdl.ChainIkSolverVel_pinv(chain)
    solver = kdl.ChainIkSolverPos_NR_JL(chain, joint_array(q_min), joint_array(q_max),
                                       fk_solver, vel_solver, 80, 1e-5)
    nominal = [4.5, 3.18, math.pi / 2]
    # A deterministic offline sample of branch alternatives. Runtime still uses the F3 seeds.
    alternate = [[rng.uniform(-3.1, 3.1) for _ in range(6)] for _ in range(7)]
    for branch in alternate:
        branch[1] = -abs(branch[1])
    seeds = [SEED_A, SEED_B, OBSERVATION_JOINTS, *alternate]
    grasp_rows, base_rows, groups = [], [], []
    for index, split in sorted(splits.items()):
        cls = CLASSES[index % len(CLASSES)]
        height = dict(salt_jar=.660, mustard_bottle=.690, tea_box=.675)[cls]
        object_pose = [rng.uniform(4.27, 4.73), rng.uniform(3.87, 4.16),
                       height, 0., 0., rng.uniform(-math.pi, math.pi)]
        key = f"offline_ik_group_{index:03d}"
        groups.append(dict(group_id=key, split=split, object_class=cls,
                           sampled_observation=object_pose, fixed_base=nominal))
        for i, (dx, dy, yaw_offset) in enumerate((
            (0., 0., 0.), (-.12, 0., 0.), (.12, 0., 0.),
            (-.09, -.045, -.05), (.09, -.045, .05), (0., -.075, 0.),
        )):
            base = [nominal[0] + dx, nominal[1] + dy, nominal[2] + yaw_offset]
            target = local_coordinates(base, object_pose)
            options = []
            for j, grasp_seed in enumerate(seeds):
                approach, features = grasp_state(cls, target, base, object_pose, grasp_seed)
                pose_choices = goals(target, approach, base[2], .04 if cls == "tea_box" else .025)
                valid = checked_ik(solver, fk_solver, pose_choices, grasp_seed)
                grasp_rows.append(dict(sample_id=f"{key}:{i}:{j}", group_id=key, split=split,
                                       label=int(valid), label_definition=LABEL_DEFINITION, **features))
                options.append(valid)
            heading = math.atan2(target[1], target[0])
            projected_extent = .505 * abs(math.sin(base[2])) + .36 * abs(math.cos(base[2]))
            # Signed gap to pickup table southern face at y=3.75 in the known map.
            clearance = 3.75 - base[1] - projected_extent
            base_rows.append(dict(
                sample_id=f"{key}:{i}", group_id=key, split=split, label=int(any(options)),
                label_definition=LABEL_DEFINITION, target_forward_m=target[0], target_left_m=target[1],
                target_height_m=target[2], heading_error_rad=heading, footprint_clearance_m=clearance,
                approach_displacement_m=math.hypot(dx, dy), **class_features(cls),
            ))
    output.mkdir(parents=True)
    for name, rows in (("grasp", grasp_rows), ("base", base_rows)):
        with (output / f"{name}_ik_records.csv").open("x", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    (output / "group_manifest.json").write_text(json.dumps(dict(
        seed=seed, urdf=str(urdf), groups=groups, joint_names=names,
        label=LABEL_DEFINITION, no_trial_execution=True,
    ), indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--urdf", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=2075)
    parser.add_argument("--groups", type=int, default=48)
    options = parser.parse_args()
    generate(options.urdf, options.output, options.seed, options.groups)
