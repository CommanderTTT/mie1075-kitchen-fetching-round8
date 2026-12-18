"""Independent full-cylinder containment bound; no command or runtime target API."""
import bisect,math
import numpy as np
from scipy.spatial.transform import Rotation,Slerp

def transform(value, tf=False):
    p=value['translation' if tf else 'position'];q=value['rotation' if tf else 'orientation'];m=np.eye(4)
    m[:3,3]=[p.get(k,0.) for k in 'xyz'];m[:3,:3]=Rotation.from_quat([q.get(k,1. if k=='w' else 0.) for k in ['x','y','z','w']]).as_matrix();return m

def interpolate(poses,t,cls,max_gap=.08):
    times=[r['source_sim'] for r in poses];i=bisect.bisect_left(times,t)
    if i==0 or i==len(times) or times[i]-times[i-1]>max_gap or times[i]<=times[i-1]:return None
    a=next((p for p in poses[i-1]['poses'] if p['name']==cls),None);b=next((p for p in poses[i]['poses'] if p['name']==cls),None)
    if a is None or b is None:return None
    a,b=transform(a),transform(b);u=(t-times[i-1])/(times[i]-times[i-1]);m=np.eye(4);m[:3,3]=(1-u)*a[:3,3]+u*b[:3,3];m[:3,:3]=Slerp([0.,1.],Rotation.from_matrix([a[:3,:3],b[:3,:3]]))([u]).as_matrix()[0];return m

def measure(poses,tf,attachment,radial=.020,axial=.010,max_gap=.08):
    stamp=tf['header']['stamp'];t=stamp['sec']+stamp['nanosec']*1e-9;base=interpolate(poses,t,'mobile_manipulator',max_gap);obj=interpolate(poses,t,'mustard_bottle',max_gap)
    if base is None or obj is None:return None
    nominal=transform(attachment['pose']);tool=base@transform(tf['transform'],True);relative=np.linalg.inv(tool)@obj;error=np.linalg.inv(nominal)@relative;bounds=[];vertices=[]
    for primitive,pose in zip(attachment['primitives'],attachment['primitive_poses']):
        if primitive['type']!=3:raise ValueError('expected frozen mustard cylinder primitive')
        height,radius=primitive['dimensions'];part=transform(pose);physical=error@part;delta=np.linalg.inv(part)@physical;cos=float(np.clip(delta[2,2],-1.,1.));sin=math.sqrt(max(0.,1-cos*cos));center=delta[:3,3]
        radial_margin=radial-float(np.linalg.norm(center[:2]))-height/2*sin
        axial_margin=height/2+axial-(abs(float(center[2]))+height/2*abs(cos)+radius*sin)
        bounds.append(min(radial_margin,axial_margin))
        # Conservative current physical navigation projection: analytic circle
        # support per world/base x/y, exact for this tilted cylinder.
        p=np.linalg.inv(base)@obj@part;axis=p[:3,2];extent=height/2*np.abs(axis)+radius*np.sqrt(np.maximum(0.,1-axis*axis));vertices.extend([p[:3,3]-extent,p[:3,3]+extent])
    vertices=np.asarray(vertices);angle=lambda u,v:math.degrees(math.acos(float(np.clip(np.dot(u,v),-1,1))))
    return {'source_sim':t,'analytic_containment_margin_m':min(bounds),'part_margins_m':bounds,'world_tilt_deg':angle(obj[:3,2],np.array([0.,0.,1.])),'nominal_object_world_tilt_deg':angle((tool@nominal)[:3,2],np.array([0.,0.,1.])),'relative_axis_error_deg':angle(relative[:3,2],nominal[:3,2]),'relative_center_error_m':float(np.linalg.norm(relative[:3,3]-nominal[:3,3])),'relative_center_tool_m':relative[:3,3].tolist(),'relative_axis_tool':relative[:3,2].tolist(),'relative_quaternion_xyzw':Rotation.from_matrix(relative[:3,:3]).as_quat().tolist(),'base_bounds_min':vertices.min(axis=0).tolist(),'base_bounds_max':vertices.max(axis=0).tolist(),'check':'full matching primitive conservative radial/axial containment; independent abort-only evidence'}
