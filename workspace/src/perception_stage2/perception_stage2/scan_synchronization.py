"""Choose a fresh unconsumed observation with its actual exact-time TF."""
def stamp_seconds(scan):return scan.header.stamp.sec+scan.header.stamp.nanosec*1e-9

def select_synchronized_scan(scans,now,last_accepted,tf_ready):
 for scan in reversed(tuple(scans)):
  stamp=stamp_seconds(scan)
  if last_accepted is not None and stamp<=last_accepted:continue
  if not -.02<=now-stamp<.5:continue
  if tf_ready(scan):return scan
 return None
