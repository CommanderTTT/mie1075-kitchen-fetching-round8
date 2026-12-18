#!/usr/bin/env python3
"""Generate and record a separate Gazebo RGB-D/label collection fixture."""
import argparse
from collections import defaultdict
import json
import math
from pathlib import Path
import random
import threading
import time
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

LABELS = {"salt_jar": 1, "mustard_bottle": 2, "tea_box": 3}
COLLECTION = "/final_edition_collection"
TOPICS = {
    "rgb": f"{COLLECTION}/rgbd/image",
    "depth": f"{COLLECTION}/rgbd/depth_image",
    "labels": f"{COLLECTION}/segmentation/labels_map",
    "intrinsics": f"{COLLECTION}/rgbd/camera_info",
}
SIM_WORLD = "simple_maze"
CAMERA = "final_edition_collection_camera"
CAMERA_FOV = 1.50098
IMAGE_WIDTH = 640
IMAGE_HEIGHT = 480


def write_pose(element, pose):
    node = element.find("pose")
    if node is None:
        node = ET.SubElement(element, "pose")
    node.text = " ".join(map(str, pose))


def configure_sensor(link, sensor_type, topic):
    sensor = ET.SubElement(link, "sensor", name=sensor_type, type=sensor_type)
    ET.SubElement(sensor, "topic").text = topic
    ET.SubElement(sensor, "always_on").text = "true"
    ET.SubElement(sensor, "update_rate").text = "8"
    camera = ET.SubElement(sensor, "camera")
    ET.SubElement(camera, "horizontal_fov").text = str(CAMERA_FOV)
    image = ET.SubElement(camera, "image")
    ET.SubElement(image, "width").text = str(IMAGE_WIDTH)
    ET.SubElement(image, "height").text = str(IMAGE_HEIGHT)
    ET.SubElement(image, "format").text = "R8G8B8"
    clip = ET.SubElement(camera, "clip")
    ET.SubElement(clip, "near").text = "0.1"
    ET.SubElement(clip, "far").text = "10.0"
    return camera


def add_gripper_visuals(link, urdf):
    robot = ET.parse(urdf)
    attachment = robot.find("joint[@name='ur5e_tool0_to_wrist_camera_joint']/origin")
    tool_rotation = Rotation.from_euler("xyz", np.fromstring(attachment.get("rpy"), sep=" "))
    tool_position = np.fromstring(attachment.get("xyz"), sep=" ")
    for finger in ("finger_left", "finger_right"):
        joint = robot.find(f"joint[@name='{finger}_joint']")
        visual_source = robot.find(f"link[@name='{finger}']/visual")
        body_origin = np.fromstring(joint.find("origin").get("xyz"), sep=" ")
        motion_axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
        visual_center = np.fromstring(visual_source.find("origin").get("xyz"), sep=" ")
        position = tool_rotation.inv().apply(body_origin + .04 * motion_axis + visual_center - tool_position)
        rpy = tool_rotation.inv().as_euler("xyz")
        visual = ET.SubElement(link, "visual", name=finger)
        write_pose(visual, [*position, *rpy])
        box = ET.SubElement(ET.SubElement(visual, "geometry"), "box")
        ET.SubElement(box, "size").text = visual_source.find("geometry/box").get("size")
        rgba = visual_source.find("material/color").get("rgba")
        material = ET.SubElement(visual, "material")
        ET.SubElement(material, "ambient").text = rgba
        ET.SubElement(material, "diffuse").text = rgba


def add_distractor(world):
    name = "unlabelled_counter_cup"
    model = ET.SubElement(world, "model", name=name)
    ET.SubElement(model, "static").text = "true"
    write_pose(model, (4.48, 3.81, .635, 0., 0., 0.))
    link = ET.SubElement(model, "link", name="cup")
    visual = ET.SubElement(link, "visual", name="cup")
    cylinder = ET.SubElement(ET.SubElement(visual, "geometry"), "cylinder")
    ET.SubElement(cylinder, "length").text = ".07"
    ET.SubElement(cylinder, "radius").text = ".024"
    material = ET.SubElement(visual, "material")
    for key in ("ambient", "diffuse"):
        ET.SubElement(material, key).text = ".46 .27 .25 1"
    return name


def generate_fixture(reference_world, reference_urdf, output, seed, count):
    if count < 10:
        raise ValueError("At least ten groups are required for the collection split")
    original = ET.parse(reference_world)
    world = original.find("world")
    if world.get("name") != SIM_WORLD:
        raise ValueError("Expected the reference kitchen world")
    for model in world.findall("model"):
        for link in model.findall("link"):
            for sensor in list(link.findall("sensor")):
                link.remove(sensor)
    for plugin in list(world.findall("plugin")):
        if plugin.get("name", "").startswith("stage4::") or "Contact" in plugin.get("name", ""):
            world.remove(plugin)
    heights = {}
    for cls, class_label in LABELS.items():
        model = world.find(f"model[@name='{cls}']")
        heights[cls] = float(model.findtext("pose").split()[2]) - .002
        model.find("static").text = "true"
        plugin = ET.SubElement(model, "plugin", filename="gz-sim-label-system",
                               name="gz::sim::systems::Label")
        ET.SubElement(plugin, "label").text = str(class_label)
    camera = ET.SubElement(world, "model", name=CAMERA)
    ET.SubElement(camera, "static").text = "true"
    write_pose(camera, [4.413, 3.529, 1.039, -.604, .379, 1.302])
    link = ET.SubElement(camera, "link", name="sensor_mount")
    add_gripper_visuals(link, reference_urdf)
    distractor = add_distractor(world)
    configure_sensor(link, "rgbd_camera", f"{COLLECTION}/rgbd")
    labels = configure_sensor(link, "segmentation", f"{COLLECTION}/segmentation")
    ET.SubElement(labels, "segmentation_type").text = "panoptic"

    rng = random.Random(seed)
    group_order = list(range(count))
    rng.shuffle(group_order)
    validation = set(group_order[: max(2, count // 6)])
    test = set(group_order[max(2, count // 6): 2 * max(2, count // 6)])
    groups = []
    for index in range(count):
        classes = list(LABELS)
        rng.shuffle(classes)
        poses = {
            cls: [x + rng.uniform(-.019, .019), 4. + rng.uniform(-.075, .075),
                  heights[cls], 0., 0., rng.uniform(-math.pi, math.pi)]
            for x, cls in zip((4.33, 4.50, 4.67), classes)
        }
        x = poses[classes[index % 3]][0]
        camera_poses = {
            "initial": [4.413 + rng.uniform(-.045, .045), 3.53 + rng.uniform(-.1, .05),
                        1.039 + rng.uniform(-.08, .08), -.604 + rng.uniform(-.20, .20),
                        .379 + rng.uniform(-.12, .16), 1.302 + rng.uniform(-.16, .16)],
            "near": [x + rng.uniform(-.035, .035), 3.72 + rng.uniform(-.04, .075),
                     .765 + rng.uniform(-.025, .035), rng.uniform(-.1, .1),
                     rng.uniform(-.07, .1), math.pi / 2 + rng.uniform(-.20, .20)],
        }
        if index % 9 == 0:
            camera_poses["background"] = [4.413, 3.53, 1.039, -.604, .379, -1.302]
        groups.append(dict(
            group_id=f"seg_group_{index:04d}",
            split="validation" if index in validation else "test" if index in test else "train",
            poses_world=poses, camera_poses_world=camera_poses,
            sunlight=dict(intensity=rng.uniform(.72, 1.25),
                          direction=[rng.uniform(-.63, -.34), rng.uniform(-.18, .25), -.90],
                          color=[rng.uniform(.82, .98) for _ in range(3)]),
            distractor_pose_world=[rng.uniform(4.3, 4.7), 3.81 if index % 3 == 0 else 4.18,
                                   .635, 0., 0., 0.],
        ))
    output.mkdir(parents=True)
    original.write(output / "collection.sdf", encoding="utf-8", xml_declaration=True)
    (output / "group_manifest.json").write_text(json.dumps(dict(
        schema="segmentation-collection-v1", seed=seed, labels=LABELS, groups=groups,
        distractor_entity=distractor,
        camera=dict(width=IMAGE_WIDTH, height=IMAGE_HEIGHT, horizontal_fov=CAMERA_FOV,
                    optical_to_gazebo_axes=[[0, 0, 1], [-1, 0, 0], [0, -1, 0]]),
        domain="offline synthetic camera only; no robot decisions use this label stream",
    ), indent=2) + "\n")


def stamp_ns(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nsec


def image_array(msg, dtype, channels):
    item = np.dtype(dtype)
    values_per_row = msg.width * channels
    if msg.step < values_per_row * item.itemsize or len(msg.data) != msg.height * msg.step:
        raise ValueError("Unexpected Gazebo image stride or payload length")
    shape = (msg.height, msg.width, channels)
    array = np.ndarray(shape, dtype=item, buffer=msg.data,
                       strides=(msg.step, channels * item.itemsize, item.itemsize))
    return array.copy()


class AlignedStreams:
    def __init__(self, node, image_type, info_type):
        self.frames = defaultdict(dict)
        self.condition = threading.Condition()
        for key, topic in TOPICS.items():
            ok = node.subscribe(info_type if key == "intrinsics" else image_type, topic, self.receiver(key))
            if not ok:
                raise RuntimeError(f"Could not subscribe to {topic}")

    def receiver(self, key):
        def receive(msg):
            stamp = stamp_ns(msg)
            with self.condition:
                self.frames[stamp][key] = msg
                for old in sorted(self.frames)[:-40]:
                    self.frames.pop(old)
                self.condition.notify()
        return receive

    def snapshot(self, after_ns, timeout=20):
        deadline = time.monotonic() + timeout
        with self.condition:
            while time.monotonic() < deadline:
                for stamp, inputs in sorted(self.frames.items(), reverse=True):
                    if stamp >= after_ns and inputs.keys() == TOPICS.keys():
                        return stamp, dict(inputs)
                self.condition.wait(timeout=max(0., deadline - time.monotonic()))
        raise TimeoutError("No same-source-stamp RGB, depth and segmentation triplet")

    def latest_stamp(self):
        with self.condition:
            if not self.frames:
                raise RuntimeError("No camera inputs")
            return max(self.frames)


def set_pose(node, name, values):
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.pose_pb2 import Pose

    request = Pose(name=name)
    request.position.x, request.position.y, request.position.z = values[:3]
    orientation = Rotation.from_euler("xyz", values[3:]).as_quat()
    (request.orientation.x, request.orientation.y,
     request.orientation.z, request.orientation.w) = orientation
    sent, response = node.request(f"/world/{SIM_WORLD}/set_pose", request, Pose, Boolean, 3000)
    if not sent or not response.data:
        raise RuntimeError(f"Gazebo rejected dataset fixture pose for {name}")


def set_training_light(node, setup):
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.light_pb2 import Light

    request = Light(name="sun", type=Light.DIRECTIONAL, range=1000., intensity=setup["intensity"],
                    attenuation_constant=.9, attenuation_linear=.01, attenuation_quadratic=.001,
                    cast_shadows=True)
    request.pose.position.z = 10.
    request.pose.orientation.w = 1.
    request.direction.x, request.direction.y, request.direction.z = setup["direction"]
    request.diffuse.r, request.diffuse.g, request.diffuse.b = setup["color"]
    request.diffuse.a = 1.
    request.specular.r = request.specular.g = request.specular.b = .2
    request.specular.a = 1.
    ok, response = node.request(f"/world/{SIM_WORLD}/light_config", request, Light, Boolean, 3000)
    if not ok or not response.data:
        raise RuntimeError("Gazebo rejected offline collection illumination")


def to_yolo(labels_rgb):
    class_ids = labels_rgb[:, :, 2]
    instance_ids = labels_rgb[:, :, 1].astype(np.uint16) * 256 + labels_rgb[:, :, 0]
    lines, areas = [], {}
    for cls, label in LABELS.items():
        matched = class_ids == label
        for instance in np.unique(instance_ids[matched]):
            mask = (matched & (instance_ids == instance)).astype(np.uint8)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if not contours:
                continue
            polygon = cv2.approxPolyDP(max(contours, key=cv2.contourArea), 1., True).reshape(-1, 2)
            if len(polygon) < 3 or mask.sum() < 64:
                continue
            polygon = polygon / np.array([mask.shape[1], mask.shape[0]])
            lines.append(f"{label - 1} " + " ".join(f"{v:.6f}" for v in polygon.ravel()))
            areas[f"{cls}:{instance}"] = int(mask.sum())
    return lines, areas


def write_static_scene(output, group, camera_pose, target):
    tree = ET.parse(output / "collection.sdf")
    world = tree.find("world")
    light = world.find("light[@name='sun']")
    sunlight = group["sunlight"]
    light.find("diffuse").text = " ".join(map(str, [*sunlight["color"], 1.]))
    light.find("direction").text = " ".join(map(str, sunlight["direction"]))
    ET.SubElement(light, "intensity").text = str(sunlight["intensity"])
    for name, pose in group["poses_world"].items():
        write_pose(world.find(f"model[@name='{name}']"), pose)
    write_pose(world.find(f"model[@name='{CAMERA}']"), camera_pose)
    write_pose(world.find("model[@name='unlabelled_counter_cup']"), group["distractor_pose_world"])
    tree.write(target, encoding="utf-8", xml_declaration=True)


def record_sample(output, group, viewpoint, stamp, inputs):
    from gz.msgs10.image_pb2 import PixelFormatType
    rgb_msg, depth_msg, label_msg = (inputs[key] for key in ("rgb", "depth", "labels"))
    formats = [m.pixel_format_type for m in (rgb_msg, depth_msg, label_msg)]
    if formats != [PixelFormatType.RGB_INT8, PixelFormatType.R_FLOAT32, PixelFormatType.RGB_INT8]:
        raise ValueError(f"Unexpected image encodings {formats}")
    rgb = image_array(rgb_msg, np.uint8, 3)
    depth = image_array(depth_msg, "<f4", 1)[:, :, 0]
    labels = image_array(label_msg, np.uint8, 3)
    if rgb.shape != labels.shape or rgb.shape[:2] != depth.shape:
        raise ValueError("Unaligned camera triplet dimensions")
    info = inputs["intrinsics"]
    if (info.width, info.height) != (rgb_msg.width, rgb_msg.height):
        raise ValueError("Camera calibration dimensions differ from RGB")
    k = np.asarray(info.intrinsics.k)
    expected_fx = info.width / (2. * math.tan(CAMERA_FOV / 2.))
    if k.shape != (9,) or not np.allclose(k[[0, 4]], expected_fx, rtol=.005):
        raise ValueError("Intrinsics differ from declared segmentation camera FOV")
    lines, areas = to_yolo(labels)
    split = "val" if group["split"] == "validation" else group["split"]
    stem = f"{group['group_id']}_{viewpoint}"
    image_path = output / "images" / split / f"{stem}.png"
    label_path = output / "labels" / split / f"{stem}.txt"
    raw_path = output / "raw" / split / f"{stem}.npz"
    for path in (image_path, label_path, raw_path):
        path.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(image_path), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)):
        raise OSError(f"Could not write {image_path}")
    label_path.write_text("\n".join(lines) + ("\n" if lines else ""))
    np.savez_compressed(raw_path, depth_m=depth, labels_rgb=labels, k=k)
    return dict(group_id=group["group_id"], split=group["split"],
                camera=viewpoint, source_stamp_ns=stamp, label_areas_px=areas,
                raw_path=str(raw_path.relative_to(output)), image_path=str(image_path.relative_to(output)),
                label_path=str(label_path.relative_to(output)))


def start_streams():
    from gz.msgs10.camera_info_pb2 import CameraInfo
    from gz.msgs10.image_pb2 import Image
    from gz.transport13 import Node
    node = Node()
    return node, AlignedStreams(node, Image, CameraInfo)


def collect(output, max_groups):
    spec = json.loads((output / "group_manifest.json").read_text())
    node, streams = start_streams()
    streams.snapshot(0, 40)
    with (output / "samples.jsonl").open("x", buffering=1) as journal:
        for group in spec["groups"][:max_groups]:
            set_training_light(node, group["sunlight"])
            set_pose(node, spec["distractor_entity"], group["distractor_pose_world"])
            for cls, pose in group["poses_world"].items():
                set_pose(node, cls, pose)
            for viewpoint, camera_pose in group["camera_poses_world"].items():
                set_pose(node, CAMERA, camera_pose)
                stamp, inputs = streams.snapshot(streams.latest_stamp() + 375_000_000)
                journal.write(json.dumps(record_sample(output,group,viewpoint,stamp,inputs))+"\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="mode", required=True)
    generate = modes.add_parser("generate")
    generate.add_argument("--reference-world", type=Path, required=True)
    generate.add_argument("--reference-urdf", type=Path, required=True)
    generate.add_argument("--output", type=Path, required=True)
    generate.add_argument("--seed", type=int, required=True)
    generate.add_argument("--groups", type=int, default=60)
    capture = modes.add_parser("capture")
    capture.add_argument("--output", type=Path, required=True)
    capture.add_argument("--max-groups", type=int, default=None)
    options = parser.parse_args()
    if options.mode == "generate":
        generate_fixture(options.reference_world, options.reference_urdf, options.output, options.seed, options.groups)
    else:
        collect(options.output, options.max_groups)


if __name__ == "__main__":
    main()
