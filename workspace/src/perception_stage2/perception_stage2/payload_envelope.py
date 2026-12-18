"""Project actual planning-model positive padding into base footprint. No truth API."""
import math

def rotation(q):
    x,y,z,w=[q.get(k,0.) for k in ['x','y','z','w']];n=math.sqrt(x*x+y*y+z*z+w*w)
    if not math.isfinite(n) or n<1e-10:raise ValueError('invalid model quaternion')
    x,y,z,w=[v/n for v in [x,y,z,w]]
    return [[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]

def footprint_bounds(base_pose,primitives,poses,radial=.020,axial=.010):
    r=rotation(base_pose['orientation']);origin=[base_pose['position'].get(k,0.) for k in 'xyz'];low=[float('inf')]*3;high=[-float('inf')]*3
    if not primitives or len(primitives)!=len(poses):raise ValueError('missing/inconsistent attached primitives')
    for primitive,pose in zip(primitives,poses):
        p=[pose['position'].get(k,0.) for k in 'xyz'];part=rotation(pose['orientation']);rot=[[sum(r[i][k]*part[k][j] for k in range(3)) for j in range(3)] for i in range(3)];center=[origin[i]+sum(r[i][k]*p[k] for k in range(3)) for i in range(3)];dims=primitive['dimensions']
        if primitive['type']==3:
            half=dims[0]/2+axial;radius=dims[1]+radial;extent=[half*abs(rot[i][2])+radius*math.sqrt(max(0.,1-rot[i][2]*rot[i][2])) for i in range(3)]
        elif primitive['type']==1:extent=[sum(abs(rot[i][j])*(dims[j]/2+(axial if j==2 else radial)) for j in range(3)) for i in range(3)]
        else:raise ValueError('unqualified primitive type')
        for i in range(3):low[i]=min(low[i],center[i]-extent[i]);high[i]=max(high[i],center[i]+extent[i])
    if not all(math.isfinite(v) for v in low+high):raise ValueError('nonfinite model envelope')
    return {'base_min_m':low,'base_max_m':high,'inside_existing_footprint':all(low[i]>=-v and high[i]<=v for i,v in enumerate([.505,.36])),'positive_radial_m':radial,'positive_axial_m':axial,'source':'current FK and planning attachment, not independent physical truth'}
