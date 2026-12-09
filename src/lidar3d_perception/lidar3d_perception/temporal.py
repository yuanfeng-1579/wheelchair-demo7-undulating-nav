"""At most three consecutive observations in latest base coordinates; no truth."""
from collections import deque
import numpy as np
from .geometry import transform_points

class TemporalBuffer:
    def __init__(self):self.frames=deque(maxlen=3)
    def push(self,stamp_ns,xyz,pose,sequence=None):
        stamp_ns=int(stamp_ns);xyz=np.asarray(xyz,float);reason=''
        if pose is None:
            self.frames.clear();return dict(xyz=xyz,frames_used=1,window_sec=0.,pose_compensated=False,reset_reason='missing pose')
        translation,rotation=pose;translation=np.asarray(translation,float);rotation=np.asarray(rotation,float)
        if not np.isfinite(translation).all():raise ValueError('nonfinite pose')
        world=transform_points(xyz,translation,rotation)
        if self.frames:
            previous=self.frames[-1]
            if not 0<stamp_ns-previous[0]<=150000000:reason='nonconsecutive timestamp'
            if sequence is not None and previous[2] is not None and sequence!=previous[2]+1:reason='sequence gap'
            if reason:self.frames.clear()
        self.frames.append((stamp_ns,world,sequence))
        while self.frames and stamp_ns-self.frames[0][0]>300000000:self.frames.popleft()
        q=rotation.copy();q[:3]*=-1
        merged=transform_points(np.concatenate([f[1] for f in self.frames])-translation,[0,0,0],q)
        return dict(xyz=merged,frames_used=len(self.frames),window_sec=(stamp_ns-self.frames[0][0])/1e9,pose_compensated=len(self.frames)>1,reset_reason=reason)
