"""Small read-only recorder/timeline correlation checks; no rendering or control."""
import math

def check_recording(metadata,initial,complete,frames=None):
    failures=[]
    def require(value,why):
        if not value:failures.append(why)
    require(bool(metadata) and metadata.get('finalized') is True,'missing/unfinalized recording')
    require(initial is not None and complete is not None,'missing initial/completion mission timeline')
    if initial and complete:
        require(initial.get('mission_id')==complete.get('mission_id'),'recording timeline belongs to conflicting missions')
        require(metadata.get('start_wall',float('inf'))<=initial['monotonic'],'recording misses initial state')
        require(metadata.get('end_wall',-1)>=complete['monotonic'],'recording ends before final stability/completion')
    count=metadata.get('frames',0);fps=metadata.get('fps',0);duration=metadata.get('duration_seconds',0)
    require(count>0 and fps>0 and duration>0,'missing readable frame count/fps/duration')
    require(abs(count/max(1,fps)-duration)<.05,'frame count/duration inconsistent')
    require(abs(duration-(metadata.get('end_wall',0)-metadata.get('start_wall',0)))<.2,'wall-clock recording duration inconsistent')
    require(metadata.get('maximum_source_age_s',float('inf'))<2.,'source stalled or source-age evidence missing')
    if frames is not None:
        require(len(frames)==count,'missing frame timing evidence')
        require(all(b['frame']==a['frame']+1 and abs((b['video_seconds']-a['video_seconds'])-1/max(1,fps))<1e-6 and b['source_sim']>=a['source_sim'] for a,b in zip(frames,frames[1:])),'frame/source timeline discontinuity')
    return {'passed':not failures,'failures':failures,'decode_required_separately':True}
