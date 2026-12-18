#!/usr/bin/env python3
"""Synchronize static kitchen boxes into MoveIt's mobile planning frame.

Gazebo and map use world coordinates. The existing robot has no map virtual
joint: its MoveIt model root is base_footprint. Re-express static boxes through
TF on every update so they do not travel with the mobile planning frame.
No payload is added here: the existing grasp attachment code owns that object.
"""
import json

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer, TransformListener


class KitchenEnvironment(Node):
    def __init__(self):
        super().__init__('kitchen_environment')
        self.declare_parameter('scene_file', '')
        with open(self.get_parameter('scene_file').value, encoding='utf-8') as stream:
            self.scene = json.load(stream)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.client = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self.pending = None
        self.applied = False
        self.obsolete_cleanup_sent = False
        self.timer = self.create_timer(0.5, self.update)

    def update(self):
        if self.pending is not None and not self.pending.done():
            return
        if self.pending is not None:
            try:
                if self.pending.result().success and not self.applied:
                    self.get_logger().info(f"Applied {len(self.scene['boxes'])} kitchen collision boxes")
                    self.applied = True
            except Exception as error:
                self.get_logger().error(str(error))
            self.pending = None
        if not self.client.service_is_ready():
            return
        try:
            transform = self.buffer.lookup_transform(
                self.scene['planning_frame'], self.scene['frame'], rclpy.time.Time())
        except Exception:
            return  # Wait for AMCL map -> odom and the robot's TF chain.
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = True
        request.scene.robot_state.is_diff = True
        # Remove obsolete kitchen v1 obstacles if attached to an existing scene.
        if not self.obsolete_cleanup_sent:
            for object_id in self.scene.get('remove_collision_ids', []):
                obsolete = CollisionObject()
                obsolete.id = object_id
                obsolete.operation = CollisionObject.REMOVE
                request.scene.world.collision_objects.append(obsolete)
        for box in self.scene['boxes']:
            obj = CollisionObject()
            obj.header.frame_id = self.scene['planning_frame']
            obj.id = box['id']
            primitive = SolidPrimitive()
            primitive.type = SolidPrimitive.BOX
            primitive.dimensions = [float(v) for v in box['size']]
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = [float(v) for v in box['center']]
            pose.orientation.w = 1.0
            obj.primitives = [primitive]
            obj.primitive_poses = [do_transform_pose(pose, transform)]
            obj.operation = CollisionObject.ADD
            request.scene.world.collision_objects.append(obj)
        self.pending = self.client.call_async(request)
        # Missing obsolete IDs may make ApplyPlanningScene return false even
        # though valid removals/additions were processed. Do not retry absent IDs.
        self.obsolete_cleanup_sent = True


def main():
    rclpy.init()
    node = KitchenEnvironment()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
