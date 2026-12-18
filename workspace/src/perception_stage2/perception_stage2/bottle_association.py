"""Depth-confirmed body/cap instance association for classical mustard only.
Image components remain separately reported. No simulator state or guessed
hidden surface enters this function; the body pose is never recomputed here.
"""
import numpy as np
from .kitchen_registry import OBJECTS


def associate_observed_cap(candidates, valid, errors, depth, k, transform):
    groups={i:[i] for i in range(len(candidates))};links=[]
    # Valid contains the unchanged supported-body fits already performed by
    # localize_supported. Two valid bodies are NEVER merged with one another.
    if valid:
        for i,candidate in enumerate(candidates):
            if i in valid:continue
            mask=candidate['mask']
            if mask.shape!=depth.shape:continue
            yy,xx=np.nonzero((mask>0)&np.isfinite(depth)&(depth>.1)&(depth<3))
            if len(xx)<40:continue
            z=depth[yy,xx]
            points=np.c_[(xx-k[2])*z/k[0],(yy-k[5])*z/k[4],z]@transform[:3,:3].T+transform[:3,3]
            matches=[]
            for body,pose in valid.items():
                cap=pose.get('cap_evidence')
                if not cap:continue # body-only remains valid; no invented cap
                expected_radius=OBJECTS['mustard_bottle']['parts'][-1]['radius']
                if abs(cap['radius_m']-expected_radius)>1e-9:continue
                # Reuse observed_cap's existing2mm plane band and4mm fitted
                # centre tolerance. Unexplained components remain ambiguous.
                same=(abs(points[:,2]-cap['top_z'])<.002)&(np.linalg.norm(points[:,:2]-np.asarray(pose['position'])[:2],axis=1)<cap['radius_m']+.004)
                if same.mean()>=.95:matches.append((body,float(same.mean())))
            if len(matches)==1:
                body,fraction=matches[0];groups[body].append(i);del groups[i]
                links.append({'component_index':i,'body_component_index':body,'depth_points':len(points),'cap_plane_and_radius_fraction':fraction,'original_component_rejection':errors.get(i),'evidence':'unique valid body plus independently observed complete cap plane/radius'})
    return {'raw_candidate_count':len(candidates),'candidate_count':len(groups),'candidate_count_semantics':'depth-associated physical instances; raw image regions retained','instance_components':list(groups.values()),'component_associations':links,'unexplained_component_indices':[i for i in groups if i not in valid],'component_provenance':[{'index':i,'bbox':c['bbox'],'confidence':c['confidence'],'body_geometry_valid':i in valid,'geometry_rejection':errors.get(i)} for i,c in enumerate(candidates)],'association_scope':'classical mustard, same synchronized RGB-D/TF frame; valid body pose unchanged'}
