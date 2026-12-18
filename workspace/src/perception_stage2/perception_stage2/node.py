import hashlib,json,os,time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy,qos_profile_sensor_data
from rclpy.time import Time
from rclpy.duration import Duration
from sensor_msgs.msg import Image,CameraInfo
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from message_filters import Subscriber,TimeSynchronizer
from tf2_ros import Buffer,TransformListener,TransformException
from .core import CLASSES,process,YoloDetector,rotation
from .roi import RefinedDetector,observable_localize
from .active_geometry import class_localize
from .request_protocol import parse_request
from .rgbd_decode import decode_pair

class PerceptionNode(Node):
    def __init__(self):
        super().__init__('target_perception')
        for key,value in [('target_class','yellow_cylinder'),('method','baseline'),('weights',''),('output_frame','base_link'),('optical_frame','wrist_camera_depth_optical_frame'),('capture_dir',''),('segmentation_device','cpu'),('publish_kitchen_obstacles',False),('continuous_mode',False)]:self.declare_parameter(key,value)
        self.requested=self.get_parameter('target_class').value;self.info=None;self.pending=None;self.last_pair=time.monotonic();self.last_capture=0.;self.sequence=0
        self.detector=None;self.detector_error=None;self.active_route=('yolo11' if self.get_parameter('method').value=='staged_yolo_classical' else self.get_parameter('method').value);self.request_id='';self.request_error=None
        self.fresh_gate=os.environ.get('MIE1075_R5_FRESH_OBSERVATION')=='1'
        self.request_received_ros_ns=0
        self.request_received_wall_ns=0
        self.ready_after_ros_ns=None
        if self.get_parameter('method').value == 'yolo11_seg':
            try:
                from .segmentation_detector import SegmentationDetector
                self.detector = SegmentationDetector(self.get_parameter('weights').value,
                                                     device=self.get_parameter('segmentation_device').value)
            except Exception as error:
                self.get_logger().error(str(error))
                self.detector_error = 'SEGMENTATION_UNAVAILABLE: ' + type(error).__name__
        elif self.get_parameter('method').value in ('yolo11','yolo11_color_roi','yolo11_depth_roi','class_yolo','staged_yolo_classical'):
            try:
                self.detector=YoloDetector(self.get_parameter('weights').value)
                if self.get_parameter('method').value in ('yolo11_color_roi','yolo11_depth_roi','class_yolo'):self.detector=RefinedDetector(self.detector,'color' if self.get_parameter('method').value in ('yolo11_color_roi','class_yolo') else 'depth')
            except Exception as e:self.detector_error='YOLO_UNAVAILABLE: '+type(e).__name__
        elif self.get_parameter('method').value not in ('baseline','class_color'):self.detector_error='UNSUPPORTED_METHOD'
        self.tf=Buffer();self.listener=TransformListener(self.tf,self)
        self.scene_guard=None
        if self.get_parameter('publish_kitchen_obstacles').value:
            from .kitchen_scene_guard import KitchenSceneGuard
            self.scene_guard=KitchenSceneGuard(self)
        self.rgb=Subscriber(self,Image,'/wrist_camera/image',qos_profile=qos_profile_sensor_data)
        self.depth=Subscriber(self,Image,'/wrist_camera/depth_image',qos_profile=qos_profile_sensor_data)
        self.sync=TimeSynchronizer([self.rgb,self.depth],30);self.sync.registerCallback(self.pair)
        self.create_subscription(CameraInfo,'/wrist_camera/camera_info',lambda m:setattr(self,'info',m),qos_profile_sensor_data)
        self.create_subscription(String,'/perception/request',self.request,10)
        self.results=self.create_publisher(String,'/perception/result',10);self.poses=self.create_publisher(PoseStamped,'/perception/pose',10)
        self.fresh_results=(self.create_publisher(String,'/perception/result_fresh',
            QoSProfile(depth=3,reliability=ReliabilityPolicy.BEST_EFFORT)) if self.fresh_gate else None)
        self.create_timer(.25,self.tick)
    def request(self,msg):
        self.pending=None
        self.request_received_ros_ns=self.get_clock().now().nanoseconds
        self.request_received_wall_ns=time.monotonic_ns()
        self.ready_after_ros_ns=None
        try:self.requested,self.active_route,self.request_id=parse_request(msg.data,self.get_parameter('method').value);self.request_error=None
        except (ValueError,TypeError):self.request_error='INVALID_STAGED_REQUEST'
    def pair(self,rgb,depth):
        self.pending=(rgb,depth,self.requested,self.request_id,time.monotonic_ns())
        self.last_pair=time.monotonic()
    def publish(self,result,stamp=None):
        result.update(detector_route=self.active_route,request_id=self.request_id,frame_id=self.get_parameter('output_frame').value,method=self.get_parameter('method').value,requested_class=self.requested)
        result.setdefault('success',False);result.setdefault('confidence',0.)
        if stamp is not None:result['observation_stamp']={'sec':stamp.sec,'nanosec':stamp.nanosec}
        if self.fresh_results is not None:
            # Feed the immediate gate first using a bounded best-effort topic.
            # The full existing reliable topic remains the independent audit.
            names=('detector_route','request_id','frame_id','requested_class','detected_class',
                   'success','status','confidence','candidate_count','observation_stamp',
                   'position','orientation','orientation_valid','kitchen_scene_ready')
            decision={key:result[key] for key in names if key in result}
            decision['producer_steady_ns']=time.monotonic_ns()
            decision['producer_ros_ns']=self.get_clock().now().nanoseconds
            self.fresh_results.publish(String(data=json.dumps(decision,separators=(',',':'),allow_nan=False)))
        self.results.publish(String(data=json.dumps(result,allow_nan=False)))
        if result['success']:
            p=PoseStamped();p.header.frame_id=result['frame_id'];p.header.stamp=stamp
            p.pose.position.x,p.pose.position.y,p.pose.position.z=result['position'];p.pose.orientation.x,p.pose.orientation.y,p.pose.orientation.z,p.pose.orientation.w=result['orientation'];self.poses.publish(p)
    def tick(self):
        if self.request_error:self.publish({'status':self.request_error});return
        if self.detector_error:self.publish({'status':self.detector_error});return
        if self.info is None:
            self.publish({'status':'MISSING_CAMERA_INFO'});return
        if self.pending is None:
            if time.monotonic()-self.last_pair>2:self.publish({'status':'NO_SYNCHRONIZED_RGBD'})
            return
        rgb,depth,requested,request_id,receive_wall_ns=self.pending
        if requested!=self.requested or request_id!=self.request_id:
            self.pending=None
            return
        stamp=rgb.header.stamp
        source_ns=Time.from_msg(stamp).nanoseconds
        trace=dict(sensor_pair_received_wall_ns=receive_wall_ns,
                   request_received_wall_ns=self.request_received_wall_ns,
                   request_received_ros_ns=self.request_received_ros_ns,
                   tick_started_wall_ns=time.monotonic_ns(),
                   tick_started_ros_ns=self.get_clock().now().nanoseconds)
        if self.fresh_gate and self.request_received_wall_ns and (
                source_ns<self.request_received_ros_ns or
                trace['tick_started_ros_ns']-source_ns>500_000_000):
            self.pending=None
            self.publish(dict(status='RGBD_OUTSIDE_FRESH_REQUEST_WINDOW',observation_timing=trace),stamp)
            return
        if abs((self.get_clock().now()-Time.from_msg(stamp)).nanoseconds)>2_000_000_000:
            self.publish({'status':'STALE_OBSERVATION'},stamp);self.pending=None;return
        if rgb.width!=self.info.width or rgb.height!=self.info.height or rgb.width!=depth.width or rgb.height!=depth.height:
            self.publish({'status':'UNALIGNED_DIMENSIONS'},stamp);self.pending=None;return
        if rgb.header.frame_id!=depth.header.frame_id or self.info.header.frame_id!=rgb.header.frame_id:
            self.publish({'status':'UNALIGNED_FRAMES'},stamp);self.pending=None;return
        try:
            tf=self.tf.lookup_transform(self.get_parameter('output_frame').value,self.get_parameter('optical_frame').value,Time.from_msg(stamp),timeout=Duration(seconds=0.))
        except TransformException:
            self.publish(dict(status='TF_UNAVAILABLE',observation_timing=trace),stamp);return
        self.pending=None
        trace['optical_tf_ready_wall_ns']=time.monotonic_ns()
        try:
            image,d,k=decode_pair(rgb,depth,self.info)
            started=time.perf_counter()
            masks=[]
            scene_instances=None
            model_ms=None
            q=tf.transform.rotation;t=tf.transform.translation;matrix=np.eye(4);matrix[:3,:3]=rotation([q.x,q.y,q.z,q.w]);matrix[:3,3]=[t.x,t.y,t.z]
            kwargs={} if self.detector is None or self.active_route=='baseline' else {'detector':self.detector}
            if isinstance(self.detector,RefinedDetector):
                self.detector.depth=d;kwargs['localizer']=observable_localize
            if self.get_parameter('method').value in ('class_color','class_yolo'):kwargs['localizer']=class_localize
            if self.active_route == 'yolo11_seg':
                scene_instances = self.detector.detect(image)
                masks = [item for item in scene_instances if item["class"]==self.requested]
                model_ms = self.detector.last_inference_ms
                kwargs['detector'] = lambda image, requested: masks
            result=process(image,d,k,matrix,self.requested,**kwargs)
            if model_ms is not None:
                if len(masks) > 1:
                    result.update(success=False, status='AMBIGUOUS_TARGET')
                result.update(
                    attempt_id=os.environ.get('MIE1075_ATTEMPT_ID'), scenario_id=os.environ.get('MIE1075_SCENARIO_ID'),
                    trial_seed=os.environ.get('MIE1075_TRIAL_SEED'), model_sha256=self.detector.checkpoint_sha256,
                    preprocessing_version='yolo11_seg_native_image_v1', optical_frame=self.get_parameter('optical_frame').value,
                    image_dimensions=[rgb.width,rgb.height], inference_ms=model_ms,
                    predicted_instances=[{'id':m['candidate_id'], 'class':m['class'], 'confidence':m['confidence'],
                        'bbox_xywh':m['bbox'], 'pixels':int(m['visible_mask'].sum()),
                        'visible_mask_sha256':hashlib.sha256(np.packbits(m['visible_mask']).tobytes()).hexdigest()}
                        for m in masks])
                if result['success']:
                    result['selected_instance_id']=masks[0]['candidate_id']
                age=(self.get_clock().now()-Time.from_msg(stamp)).nanoseconds/1e9
                result['result_age_sim_s']=age
                if age < 0. or age > .5:
                    result.update(success=False,status='STALE_SEGMENTATION_RESULT')
            if self.scene_guard is not None:
                self.scene_guard.observe(image,d,self.info.k,matrix,self.requested,stamp,
                                         instances=scene_instances)
                result['kitchen_scene_ready']=self.scene_guard.ready(self.requested)
                if self.scene_guard.continuous:
                    result['kitchen_scene_diagnostics']=self.scene_guard.diagnostics()
                if self.fresh_gate and self.request_received_wall_ns:
                    if not result['kitchen_scene_ready']:
                        self.ready_after_ros_ns=None
                    elif self.ready_after_ros_ns is None:
                        self.ready_after_ros_ns=self.get_clock().now().nanoseconds
                    trace['fresh_window_scene_ready_ros_ns']=self.ready_after_ros_ns
                    if result['success'] and (self.ready_after_ros_ns is None or
                                             source_ns<self.ready_after_ros_ns):
                        result.update(success=False,status='WAIT_FRESH_RGBD_AFTER_SCENE_READY')
            result['decision_wall_ms']=(time.perf_counter()-started)*1000.
            trace['published_wall_ns']=time.monotonic_ns()
            trace['published_ros_ns']=self.get_clock().now().nanoseconds
            result['observation_timing']=trace
            self.publish(result,stamp)
            folder=self.get_parameter('capture_dir').value
            if folder and time.monotonic()-self.last_capture>1:
                root=Path(folder);root.mkdir(parents=True,exist_ok=True);self.sequence+=1;name=f'frame_{self.sequence:05d}'
                arrays=dict(rgb=image,depth=d,k=k,transform=matrix)
                if masks:
                    arrays['visible_masks_packed']=np.stack([np.packbits(m['visible_mask']) for m in masks])
                np.savez_compressed(root/(name+'.npz'),**arrays)
                (root/(name+'.json')).write_text(json.dumps(dict(result,rgb_stamp=[stamp.sec,stamp.nanosec],depth_stamp=[depth.header.stamp.sec,depth.header.stamp.nanosec],camera_info_frame=self.info.header.frame_id),indent=2));self.last_capture=time.monotonic()
        except (ValueError,TypeError) as e:self.publish({'status':str(e)},stamp)

def main():
    rclpy.init();node=PerceptionNode()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
