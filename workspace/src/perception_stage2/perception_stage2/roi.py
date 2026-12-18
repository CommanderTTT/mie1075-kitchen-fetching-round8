"""Optional detection-conditioned RGB-D masks. No truth inputs or geometry-gate changes."""
import cv2
import numpy as np
from .core import SPECS

class RefinedDetector:
    """A: depth-connected foreground; B: class HSV inside YOLO ROIs.

    Deduplicate only masks with >=80% containment and overlapping detections;
    disjoint physical objects remain distinct and retain AMBIGUOUS_TARGET.
    """
    def __init__(self, detector, mode='color'):
        if mode not in ('color','depth'): raise ValueError('INVALID_ROI_MODE')
        self.detector=detector; self.mode=mode; self.depth=None

    def __call__(self,image,requested):
        candidates=self.detector(image,requested);out=[]
        hsv=cv2.cvtColor(image,cv2.COLOR_BGR2HSV)
        lo,hi=SPECS[requested]['hsv']
        colored=cv2.inRange(hsv,np.array(lo),np.array(hi))
        for c in sorted(candidates,key=lambda c:-c['confidence']):
            x,y,w,h=c['bbox'];mask=np.zeros(image.shape[:2],np.uint8)
            # Small pixel allowance for detector rounding, never whole-image fallback.
            pad=3;x0=max(0,x-pad);y0=max(0,y-pad);x1=min(image.shape[1],x+w+pad);y1=min(image.shape[0],y+h+pad)
            if self.mode=='color':
                mask[y0:y1,x0:x1]=colored[y0:y1,x0:x1]
                mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,np.ones((3,3),np.uint8))
            else:
                if self.depth is None: raise ValueError('DEPTH_NOT_BOUND')
                d=self.depth[y0:y1,x0:x1];valid=np.isfinite(d)&(d>.1)&(d<3)
                # Tight 4cm depth mode instead of legacy +/-12cm foreground band.
                if valid.sum()<25: continue
                bins=np.floor(d[valid]/.04).astype(int);peak=np.bincount(bins).argmax()
                mask[y0:y1,x0:x1]=(valid&(abs(d-(peak+.5)*.04)<.04)).astype(np.uint8)*255
            n,labels,stats,_=cv2.connectedComponentsWithStats(mask)
            for label in range(1,n):
                if stats[label,cv2.CC_STAT_AREA]<45:continue
                component=(labels==label).astype(np.uint8)*255
                if self.mode=='color': component=cv2.erode(component,np.ones((3,3),np.uint8))
                if np.count_nonzero(component)<25:continue
                duplicate=False
                for old in out:
                    inter=np.count_nonzero((component>0)&(old['mask']>0))
                    if inter/min(np.count_nonzero(component),np.count_nonzero(old['mask']))>=.8:
                        duplicate=True;break
                if not duplicate:out.append({**c,'mask':component,'roi_mode':self.mode})
        return out


def observable_localize(candidate,depth,k,transform):
    """Keep all legacy gates and require a verified endpoint for inferred height.

    Image border alone proves truncation, not visibility of the opposite physical
    endpoint (it can be occluded by the gripper). Never guess the missing center.
    """
    from .core import localize
    pose=localize(candidate,depth,k,transform)
    inferred=pose['height_inferred_from']
    if inferred=='visible_bottom':
        raise ValueError('BOTTOM_ENDPOINT_NOT_VERIFIED')
    if inferred=='visible_top' and not pose['observed_top_cap_valid']:
        raise ValueError('CLIPPED_TOP_ENDPOINT_NOT_VERIFIED')
    return pose
