"""Non-target collision objects from RGB-D observations, never spawn coordinates."""
import json
import math
import time
from collections import Counter
from std_msgs.msg import String
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import Pose, TransformStamped
from moveit_msgs.msg import CollisionObject, PlanningSceneComponents
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from shape_msgs.msg import SolidPrimitive
from tf2_geometry_msgs import do_transform_pose
from rclpy.time import Time
from .core import process
from .kitchen_registry import OBJECTS
from .kitchen_localize import localize_supported

def observed_box_occupancy(candidate,depth,k,transform):
    return localize_supported(candidate,depth,k,transform,occupancy_only=True)


def primitive_pose(obj):
    transform = TransformStamped()
    p = obj.pose
    transform.transform.translation.x = p.position.x
    transform.transform.translation.y = p.position.y
    transform.transform.translation.z = p.position.z
    transform.transform.rotation = p.orientation
    if not any((p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)):
        transform.transform.rotation.w = 1.
    return do_transform_pose(obj.primitive_poses[0], transform)


def close_translation_and_rotation(a, qa, b, qb):
    distance = math.dist((a.x, a.y, a.z), (b.x, b.y, b.z))
    dot = abs(sum(getattr(qa, key)*getattr(qb, key) for key in ("x", "y", "z", "w")))
    return distance <= .001 and dot >= math.cos(.001/2.)


def same_observed_geometry(expected, actual):
    if actual.header.frame_id != expected.header.frame_id or len(actual.primitives) != 1 or len(actual.primitive_poses) != 1:
        return False
    if (actual.primitives[0].type != expected.primitives[0].type or
            list(actual.primitives[0].dimensions) != list(expected.primitives[0].dimensions)):
        return False
    a, b = primitive_pose(expected), primitive_pose(actual)
    return close_translation_and_rotation(a.position, a.orientation, b.position, b.orientation)


class KitchenSceneGuard:
    RPC_TIMEOUT_S = 1.5

    def __init__(self,node):
        self.node = node
        self.client = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.reader = node.create_client(GetPlanningScene, "/get_planning_scene")
        self.cache = {}
        self.source_route = {}
        self.occupancy_evidence = {}
        self.pending = None
        self.pending_reader = None
        self.outstanding_diff = None
        self.last_success = 0.
        self.current_class = None
        self.applied_ids = set()
        self.pending_ids = set()
        self.placed = set()
        self.sequence = 0
        self.request_started = None
        self.events = Counter()
        self.next_reconcile = 0.
        self.continuous = node.get_parameter("continuous_mode").value
        node.create_timer(.2, self.update)
        if self.continuous:
            self.state_sub = node.create_subscription(
                String, "/continuous/object_states", self.states,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def trace(self, event):
        self.events[event] += 1
        if event != "apply_ack":
            self.node.get_logger().info("MIE1075_R3_OBSTACLE_SCENE " + json.dumps({
                "event": event, "request_id": self.sequence, "target": self.current_class,
                "wall_s": time.monotonic(), "ros_s": self.node.get_clock().now().nanoseconds/1e9,
                "apply_elapsed_ms": None if self.request_started is None else
                    (time.monotonic() - self.request_started) * 1000.,
                "confirmed_ids": sorted(self.applied_ids), "requested_ids": sorted(self.pending_ids),
            }))

    def diagnostics(self):
        return {
            "cached": sorted(self.cache), "obstacle_source_route": self.source_route,
            "box_occupancy_evidence": self.occupancy_evidence,
            "applied": sorted(self.applied_ids), "placed": sorted(self.placed),
            "ack_age_wall_s": time.monotonic() - self.last_success,
            "rpc_request_id": self.sequence, "rpc_events": dict(self.events),
            "apply_in_flight": self.pending is not None,
            "readback_required": self.outstanding_diff is not None and self.pending is None,
        }

    def states(self,msg):
        data=json.loads(msg.data)
        self.placed={c for c,v in data['objects'].items() if v['state'] in ['PLACED','VERIFIED']}
        for c in self.placed:
            self.cache.pop(c,None)
            self.source_route.pop(c,None)
            self.occupancy_evidence.pop(c,None)
    def observe(self,image,depth,k,matrix,requested,stamp,instances=None):
        if requested not in OBJECTS:return
        self.current_class=requested
        for other in OBJECTS:
            if other==requested or other in self.placed:continue
            def recover(detector=None):
                options={} if detector is None else {'detector':detector}
                result=process(image,depth,k,matrix,other,**options)
                if (other=='tea_box' and not result.get('success') and result.get('candidate_count')==1
                    and any(reason.startswith(('BOX_NARROW_FACE_', 'BOX_NARROW_EDGE_'))
                            for reason in result.get('rejections',()))):
                    result=process(image,depth,k,matrix,other,localizer=observed_box_occupancy,**options)
                return result
            def usable(result):
                return result.get('success') and result['confidence']>=.65
            matches=[item for item in instances if item['class']==other] if instances is not None else []
            result=recover()
            route='legacy_obstacle_geometry'
            if not usable(result) and len(matches)==1:
                result=recover(lambda _image,_class:matches)
                route='same_frame_instance_mask'
            if not usable(result):continue
            try:
                transform=self.node.tf.lookup_transform('map','base_link',Time.from_msg(stamp));p=Pose();p.position.x,p.position.y,p.position.z=result['position'];p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w=result.get('orientation',[0.,0.,0.,1.]);self.cache[other]=(do_transform_pose(p,transform),result.get('collision_envelope_dimensions'))
                self.source_route[other]={'route':route,'source_sim':[stamp.sec,stamp.nanosec]}
                if result.get('collision_envelope_only'):
                    self.occupancy_evidence[other]=dict(source_sim=[stamp.sec,stamp.nanosec],
                        dimensions_m=result['collision_envelope_dimensions'],
                        visible_face_span_m=result['observed_face_span_m'])
                else:
                    self.occupancy_evidence.pop(other,None)
            except Exception:continue
    def reconcile(self, now):
        if self.pending_reader is None:
            if now < self.next_reconcile or not self.reader.service_is_ready():
                return
            request = GetPlanningScene.Request()
            request.components.components = (
                PlanningSceneComponents.WORLD_OBJECT_GEOMETRY |
                PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
            self.pending_reader = self.reader.call_async(request)
            self.read_deadline = now + self.RPC_TIMEOUT_S
            self.trace("readback_send")
            return
        if not self.pending_reader.done():
            if now >= self.read_deadline:
                self.reader.remove_pending_request(self.pending_reader)
                self.pending_reader = None
                self.node.destroy_client(self.reader)
                self.reader = self.node.create_client(GetPlanningScene, "/get_planning_scene")
                self.next_reconcile = now + .5
                self.trace("readback_timeout")
            return
        try:
            scene = self.pending_reader.result().scene
        except Exception:
            self.pending_reader = None
            self.next_reconcile = now + .5
            self.trace("readback_failed")
            return
        self.pending_reader = None
        observed = {"observed_" + name for name in OBJECTS}
        world = {obj.id: obj for obj in scene.world.collision_objects if obj.id in observed}
        attached = {obj.object.id for obj in scene.robot_state.attached_collision_objects}
        if attached.intersection(observed):
            self.next_reconcile = now + .5
            self.trace("unexpected_observed_attachment")
            return
        diff_reconciled = all(
            (obj.id not in world) if obj.operation == CollisionObject.REMOVE else
            (obj.id in world and same_observed_geometry(obj, world[obj.id]))
            for obj in self.outstanding_diff
        )
        self.applied_ids = {name for name in OBJECTS if "observed_" + name in world}
        self.outstanding_diff = None
        if diff_reconciled and self.applied_ids == self.pending_ids:
            try:
                current = self.node.tf.lookup_transform("base_footprint", "map", Time()).transform
                previous = self.request_transform
                current_frame = close_translation_and_rotation(
                    current.translation, current.rotation, previous.translation, previous.rotation)
            except Exception:
                current_frame = False
            self.last_success = now if current_frame else 0.
            self.trace("readback_confirmed" if current_frame else "readback_confirmed_in_previous_frame")
        else:
            # An acknowledged read tells us which old changes actually arrived.
            # A fresh diff will be based on that scene and current sensor cache.
            self.last_success = 0.
            self.trace("readback_mismatch")
        self.node.destroy_client(self.client)
        self.client = self.node.create_client(ApplyPlanningScene, "/apply_planning_scene")

    def update(self):
        now = time.monotonic()
        if self.pending is not None:
            if not self.pending.done():
                if now < self.apply_deadline:
                    return
                self.client.remove_pending_request(self.pending)
                self.pending = None
                self.trace("apply_timeout")
            else:
                try:
                    success = self.pending.result().success
                except Exception:
                    success = False
                self.pending = None
                if success:
                    self.last_success = now
                    self.applied_ids = set(self.pending_ids)
                    self.outstanding_diff = None
                    self.trace("apply_ack")
                else:
                    self.trace("apply_unconfirmed")
        if self.outstanding_diff is not None:
            self.reconcile(now)
            return
        if not self.client.service_is_ready() or (not self.cache and not (self.continuous and self.placed)):
            return
        try:
            tf = self.node.tf.lookup_transform("base_footprint", "map", Time())
        except Exception:
            return
        req = ApplyPlanningScene.Request()
        req.scene.is_diff = True
        req.scene.robot_state.is_diff = True
        self.pending_ids = set(self.applied_ids)
        for cls in ({self.current_class} | self.placed).intersection(self.applied_ids):
            old = CollisionObject()
            old.id = "observed_" + cls
            old.operation = CollisionObject.REMOVE
            req.scene.world.collision_objects.append(old)
            self.pending_ids.discard(cls)
        for cls, (pose, envelope) in self.cache.items():
            if cls == self.current_class or cls in self.placed:
                continue
            spec = OBJECTS[cls]
            obj = CollisionObject()
            obj.id = "observed_" + cls
            obj.header.frame_id = "base_footprint"
            obj.pose.orientation.w = 1.
            obj.operation = CollisionObject.ADD
            if spec.get("shape") == "box":
                kind = SolidPrimitive.BOX
                dimensions = envelope or [spec["width"], spec["depth"], spec["height"]]
            else:
                kind = SolidPrimitive.CYLINDER
                dimensions = [spec["height"], spec["radius"]]
            obj.primitives = [SolidPrimitive(type=kind, dimensions=dimensions)]
            obj.primitive_poses = [do_transform_pose(pose, tf)]
            req.scene.world.collision_objects.append(obj)
            self.pending_ids.add(cls)
        if req.scene.world.collision_objects or (self.continuous and self.placed):
            self.sequence += 1
            self.request_started = now
            self.request_transform = tf.transform
            if self.pending_ids != self.applied_ids:
                self.trace("observed_object_transition")
            self.outstanding_diff = list(req.scene.world.collision_objects)
            self.pending = self.client.call_async(req)
            self.apply_deadline = now + self.RPC_TIMEOUT_S

    def ready(self,requested):
        awaiting_readback = self.outstanding_diff is not None and self.pending is None
        return (
            requested in OBJECTS and requested not in self.placed and requested not in self.applied_ids
            and all(c in self.cache and c in self.applied_ids
                    for c in OBJECTS if c != requested and c not in self.placed)
            and not awaiting_readback and time.monotonic() - self.last_success < .5
        )
