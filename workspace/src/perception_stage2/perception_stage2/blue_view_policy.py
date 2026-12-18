"""Choose at most two existing collision-approved views using measured geometry."""
import itertools,numpy as np

def ray_occluded(camera,targets,boxes):
    flags=np.zeros(len(targets),bool)
    for box in boxes:
        inv=np.linalg.inv(np.asarray(box['transform']));origin=(inv@np.r_[camera,1.])[:3];end=(np.c_[targets,np.ones(len(targets))]@inv.T)[:,:3];direction=end-origin;half=np.asarray(box['size'])/2
        inverse=np.divide(1.,direction,out=np.full_like(direction,np.inf),where=abs(direction)>1e-10)
        low=(-half-origin)*inverse;high=(half-origin)*inverse;near=np.max(np.minimum(low,high),axis=1);far=np.min(np.maximum(low,high),axis=1);flags|=(far>=near)&(far>0)&(near<1)
    return float(np.mean(flags))

def choose_view(views,visited,current_joints,hint=None,pose=None,k=None):
    remaining=[v for v in views if v['id'] not in visited]
    if not remaining or len(visited)>=2:return None,[]
    # No detection: prior validated observation, never a fabricated target pose.
    if hint is None and not (pose and pose.get('success')):
        priority={55:3,58:2,51:1};rank=[{'id':v['id'],'score':priority[v['id']],'source':'no target geometry; bounded safe-view fallback'} for v in remaining];rank.sort(key=lambda r:-r['score']);return rank[0]['id'],rank
    center=np.array(pose['position'] if pose and pose.get('success') else hint)
    uncertainty=.01 if pose and pose.get('success') else .05
    # Expected body samples are for visibility ranking ONLY, never pose output.
    size=np.array([.1,.1,.14])+2*uncertainty
    targets=np.array([center+np.array(sign)*size/2 for sign in itertools.product([-1,0,1],repeat=3)])
    rank=[];fx,fy,cx,cy=[k[i] for i in [0,4,2,5]]
    for v in remaining:
        t=np.asarray(v['camera_T_base_link']);camera=t[:3,3];p=(targets-camera)@t[:3,:3];uv=p[:,:2]/p[:,2,None]*[fx,fy]+[cx,cy];inside=(p[:,2]>.12)&(uv[:,0]>5)&(uv[:,0]<635)&(uv[:,1]>5)&(uv[:,1]<475);occlusion=ray_occluded(camera,targets,v['fingers']);cost=float(np.linalg.norm(np.array(v['joints'])-current_joints));distance=float(np.linalg.norm(center-camera));direction=center-camera;direction/=max(1e-9,np.linalg.norm(direction));top_incidence=abs(float(direction[2]));novelty=1.
        if visited:
            dirs=[]
            for old in views:
                if old['id'] in visited:
                    d=center-np.asarray(old['camera_T_base_link'])[:3,3];d/=max(1e-9,np.linalg.norm(d));dirs.append(1-abs(float(d@direction)))
            novelty=max(dirs,default=1.)
        score=100*float(inside.mean())-80*occlusion+10*top_incidence+20*novelty-5*cost-3*abs(distance-.55)
        rank.append({'id':v['id'],'score':score,'source':'measured RGB-D geometry; FK and actual current joints','in_frame_fraction':float(inside.mean()),'predicted_finger_occlusion':occlusion,'motion_joint_norm':cost,'distance_m':distance,'top_incidence':top_incidence,'novelty':novelty})
    rank.sort(key=lambda r:-r['score']);return rank[0]['id'],rank
