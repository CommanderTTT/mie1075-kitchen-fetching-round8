import numpy as np
from perception_stage2.kitchen_registry import OBJECTS
from perception_stage2.kitchen_cap import observed_cap

def frame():
 k=[500.,0,100.,0,500.,100.,0,0,1.];t=np.diag([1.,-1.,-1.,1.]);t[2,3]=1.;y,x=np.indices((200,200));mask=(x-100)**2+(y-100)**2<(.026/.28*500)**2;d=np.full((200,200),.4,np.float32);d[mask]=.28;return d,k,t

def test_full_metric_cap_has_independent_surface_evidence():
 d,k,t=frame();r=observed_cap(d,k,t,np.zeros(2),.6,OBJECTS['salt_jar']);assert r and abs(r['top_z']-.72)<1e-6 and r['coverage']>.85

def test_missing_half_cap_is_not_invented():
 d,k,t=frame();d[:,:100]=np.nan;assert observed_cap(d,k,t,np.zeros(2),.6,OBJECTS['salt_jar']) is None

def test_wrong_height_cannot_supply_class_confirmation():
 d,k,t=frame();d[d<.3]=.26;assert observed_cap(d,k,t,np.zeros(2),.6,OBJECTS['salt_jar']) is None
