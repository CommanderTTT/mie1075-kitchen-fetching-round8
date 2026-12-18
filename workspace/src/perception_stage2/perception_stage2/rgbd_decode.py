"""Strict direct ROS image decoding; preserve NaNs, dimensions, frame and source time."""
import numpy as np

def decode_pair(rgb,depth,info):
    if (rgb.width,rgb.height)!=(depth.width,depth.height) or (rgb.width,rgb.height)!=(info.width,info.height):raise ValueError('UNALIGNED_DIMENSIONS')
    if rgb.header.frame_id!=depth.header.frame_id or rgb.header.frame_id!=info.header.frame_id:raise ValueError('UNALIGNED_FRAMES')
    if (rgb.header.stamp.sec,rgb.header.stamp.nanosec)!=(depth.header.stamp.sec,depth.header.stamp.nanosec):raise ValueError('UNSYNCHRONIZED_RGBD')
    if rgb.encoding not in ('rgb8','bgr8') or depth.encoding not in ('32FC1','16UC1'):raise ValueError('UNSUPPORTED_DEPTH_ENCODING')
    image=np.frombuffer(rgb.data,dtype=np.uint8).reshape(rgb.height,rgb.step)[:,:rgb.width*3].reshape(rgb.height,rgb.width,3).copy()
    if rgb.encoding=='rgb8':image=image[:,:,::-1].copy()
    dtype=np.dtype(('>' if depth.is_bigendian else '<')+('f4' if depth.encoding=='32FC1' else 'u2'));z=np.frombuffer(depth.data,dtype=dtype).reshape(depth.height,depth.step//dtype.itemsize)[:,:depth.width].astype(np.float32)
    if depth.encoding=='16UC1':z*=.001
    return image,z,np.array(info.k)
