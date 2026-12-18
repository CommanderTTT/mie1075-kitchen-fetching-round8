#!/usr/bin/env python3
import copy,json
from recording_evidence import check_recording
m={'finalized':True,'start_wall':1.,'end_wall':11.,'frames':250,'fps':25,'duration_seconds':10.,'maximum_source_age_s':.3};i={'mission_id':'one','monotonic':2.};c={'mission_id':'one','monotonic':10.};cases=[]
def test(name,metadata=m,initial=i,complete=c,expected=False):
 v=check_recording(metadata,initial,complete);cases.append({'name':name,'passed':v['passed']==expected,'actual':v});assert cases[-1]['passed'],cases[-1]
test('complete same-run wall recording',expected=True);test('missing metadata',metadata={});test('missing initial timeline',initial=None);test('incomplete mission',complete=None)
for name,key,value in [('unfinalized','finalized',False),('late start','start_wall',3.),('early finish','end_wall',9.),('source frozen','maximum_source_age_s',2.1),('truncated frame count','frames',2490)]:
 n=copy.deepcopy(m);n[key]=value;test(name,metadata=n)
test('wrong mission result',complete={'mission_id':'other','monotonic':10.})
print(json.dumps({'passed':True,'cases':cases},indent=2))
