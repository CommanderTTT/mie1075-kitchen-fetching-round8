"""Source-time alignment for passive Gazebo evaluation; never robot control."""
def source_sim(packet):
    """Gazebo protobuf JSON uses sec/nsec; retain old recordings as fallback."""
    data=packet.get('data',{})
    stamp=data.get('header',{}).get('stamp') if isinstance(data,dict) else None
    if stamp is None:stamp=packet.get('header',{}).get('stamp')
    if stamp is None:return None
    return float(stamp.get('sec',0))+int(stamp.get('nsec',stamp.get('nanosec',0)))*1e-9

def align_packets(packets,clock):
    """Return copies with wall mapped from source clock, preserving receive wall."""
    import numpy as np
    result=[]
    for packet in packets:
        row=dict(packet);stamp=source_sim(row)
        if stamp is not None:
            row['received_wall']=row['wall'];row['source_sim']=stamp
            row['wall']=float(np.interp(stamp,clock[:,1],clock[:,0]))
        result.append(row)
    return result
