"""Offline fixture generation for the final-edition continuous-mission design."""
import argparse
import itertools
import json
import math
import random
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
REGISTRY = ROOT / "src/perception_stage2/perception_stage2/kitchen_objects.json"
GAZEBO_CONFIG = ROOT / "src/mobile_manipulator_gazebo/config"
REFERENCE_START = [-4.0, 0.0, 0.0]
REFERENCE_X = dict(mustard_bottle=4.34, salt_jar=4.50, tea_box=4.66)
FAMILY_ORDER = (
    "combined", "robot_only", "object_only", "combined",
    "combined", "robot_only", "object_only", "combined",
    "combined", "combined", "combined", "combined",
)
TEA_YAW_DEGREES = (30, 48, 62, 80, -34, -61, -83, 90, -70, 15)


def start_clear(pose, occupancy, metadata):
    x, y, yaw = pose
    ox, oy, _ = metadata["origin"]
    m_per_pixel = metadata["resolution"]
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    # Oversample the rectangular footprint and its padding at 2.5 cm.
    for i, j in itertools.product(range(43), range(31)):
        dx, dy = i * .025 - .525, j * .025 - .375
        col = math.floor((x + cos_yaw * dx - sin_yaw * dy - ox) / m_per_pixel)
        row = occupancy.height - 1 - math.floor(
            (y + sin_yaw * dx + cos_yaw * dy - oy) / m_per_pixel
        )
        if not (0 <= col < occupancy.width and 0 <= row < occupancy.height):
            return False
        if occupancy.getpixel((col, row)) / 255 <= 1 - metadata["free_thresh"]:
            return False
    return True


def object_layout_valid(objects, radii, table):
    cx, cy, _ = table["center"]
    sx, sy, _ = table["size"]
    for name, pose in objects.items():
        x, y = pose[:2]
        margin = radii[name] + .015
        if abs(x - cx) + margin >= sx / 2 or abs(y - cy) + margin >= sy / 2:
            return "support boundary"
    for (a, pose_a), (b, pose_b) in itertools.combinations(objects.items(), 2):
        if math.dist(pose_a[:2], pose_b[:2]) <= radii[a] + radii[b] + .015:
            return "overlapping inflated object footprints"
    return None


def design(seed):
    rng = random.Random(seed)
    registry = json.loads(REGISTRY.read_text())
    specs = registry["objects"]
    table = next(item for item in json.loads(
        (GAZEBO_CONFIG / "kitchen_scene.json").read_text())["boxes"]
        if item["model"] == "pick_table")
    radii = {
        name: math.hypot(spec["width"], spec["depth"]) / 2
        if spec.get("shape") == "box" else spec["radius"]
        for name, spec in specs.items()
    }
    metadata = yaml.safe_load((GAZEBO_CONFIG / "kitchen_stage1.yaml").read_text())
    with Image.open(GAZEBO_CONFIG / metadata["image"]) as image:
        occupancy = image.convert("L")
    reference = {
        name: [x, 4., registry["support_z_m"] + specs[name]["height"] / 2 + .002,
               0., 0., 0.]
        for name, x in REFERENCE_X.items()
    }
    cases, rejected = [], []
    angle_index = 0
    for index, family in enumerate(FAMILY_ORDER):
        scenario_id = f"R2F{index + 1:02d}"
        heading_sign = 1 if index in (0, 1, 4, 8, 10) else -1
        pose = REFERENCE_START
        objects = reference
        if family in ("robot_only", "combined"):
            for _ in range(100):
                pose = [-4. + rng.choice((-1, 1)) * rng.uniform(.14, .40),
                        rng.choice((-1, 1)) * rng.uniform(.22, .95),
                        heading_sign * rng.uniform(.35, 1.45)]
                if start_clear(pose, occupancy, metadata):
                    break
                rejected.append(dict(scenario_id=scenario_id, start=pose,
                                     reason="footprint crosses occupied or unknown map"))
            else:
                raise RuntimeError(f"{scenario_id} has no admissible start")
        if family in ("object_only", "combined"):
            for _ in range(100):
                objects = {}
                for name, x in zip(rng.sample(list(reference), len(reference)),
                                   (4.33, 4.50, 4.67)):
                    z = reference[name][2]
                    yaw = (math.radians(TEA_YAW_DEGREES[angle_index])
                           if name == "tea_box" else rng.uniform(-math.pi, math.pi))
                    objects[name] = [x + rng.uniform(-.028, .028),
                                     4. + rng.choice((-1, 1)) * rng.uniform(.024, .075),
                                     z, 0., 0., yaw]
                reason = object_layout_valid(objects, radii, table)
                if reason is None:
                    break
                rejected.append(dict(scenario_id=scenario_id, poses=objects, reason=reason))
            else:
                raise RuntimeError(f"{scenario_id} has no admissible object layout")
            angle_index += 1
        if not start_clear(pose, occupancy, metadata) or object_layout_valid(objects, radii, table):
            raise RuntimeError("Reference or generated fixture violates design bounds")
        cases.append(dict(
            scenario_id=scenario_id, family=family, trial_seed=rng.randrange(2**31),
            robot_start_map=pose, amcl_prior_map=pose, amcl_prior_policy="exact initial mean",
            object_spawn_world=objects, support_surface="pick_table",
            destination_config="config/continuous_delivery_targets.yaml",
            variant_order=(["R2_CONTROL", "R2_AI"] if index % 2 == 0
                           else ["R2_AI", "R2_CONTROL"]),
        ))
    return dict(schema="continuous-case-design-v1", status="design_requires_settled_pose_pilot",
                sampling_seed=seed, cases=cases, rejected_fixtures=rejected)


def apply(scene, case, formal=False):
    """Change only initial poses and the declared AMCL prior for a fresh mission."""
    spawn = case["robot_start_map"]
    prior = case["amcl_prior_map"]
    if len(spawn) != 3 or len(prior) != 3:
        raise ValueError("Expected planar starts [x, y, yaw]")
    manifest_path = scene / "manifest.json"
    manifest = json.loads(manifest_path.read_text())
    expected_objects = {item["class"] for item in manifest["objects"]}
    if set(case["object_spawn_world"]) != expected_objects:
        raise ValueError("Fixture must supply exactly one pose for each mission object")
    for name in ("world.sdf", "world_without_recording.sdf"):
        path = scene / name
        tree = ET.parse(path)
        for cls, pose in case["object_spawn_world"].items():
            tree.find(f"world/model[@name='{cls}']/pose").text = " ".join(map(str, pose))
        tree.write(path, encoding="utf-8", xml_declaration=True)
    for item in manifest["objects"]:
        pose = case["object_spawn_world"][item["class"]]
        item.update(initial_origin_world=pose[:3], initial_rpy_world=pose[3:])
    manifest["robot_spawn"] = [*spawn[:2], manifest["robot_spawn"][2], 0., 0., spawn[2]]
    manifest["formal_initial_pose"] = manifest["robot_spawn"]
    manifest["scenario_id"] = case["scenario_id"]
    manifest["initial_prior_map"] = prior
    manifest["formal_acceptance_eligible"] = formal
    (scene / "initial_condition_case.json").write_text(json.dumps(case, indent=2) + "\n")
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n")
    nav_path = scene / "nav2_params.yaml"
    nav = yaml.safe_load(nav_path.read_text())
    nav['global_costmap']['global_costmap']['ros__parameters']['always_send_full_costmap'] = True
    nav["amcl"]["ros__parameters"]["initial_pose"].update(zip(("x", "y", "yaw"), prior))
    nav_path.write_text(yaml.safe_dump(nav, sort_keys=False))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = design(args.seed)
    with args.output.open("x") as stream:
        json.dump(result, stream, indent=2)
        stream.write("\n")
