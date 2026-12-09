"""Offline assumed braking-distance budget, never issues control or safety clearance."""
import math

def required_distance(speed):
 if not math.isfinite(speed) or speed<0:raise ValueError('nonnegative finite speed required')
 return .30+.45*speed+speed*speed/(2*.60)+.30

def assess_budget(input_distance,output_distance,latency_seconds,speed):
 required=required_distance(speed);a=input_distance>=required;b=output_distance is not None and output_distance>=required;c=latency_seconds is not None and 0<=latency_seconds<=.45
 return dict(required_m=required,input_distance_m=input_distance,output_distance_m=output_distance,measured_latency_sec=latency_seconds,input_distance_pass=bool(a),output_distance_pass=bool(b),reaction_budget_pass=bool(c),distance_and_latency_pass=bool(a and b and c),note='Assumed kinematic budget only; not a navigation/brake safety test.')

def pose_x_at(stamp_ns,stamps_ns,poses):
 """Interpolate measured acquisition TF; never extrapolate a future pose."""
 import numpy as np
 if not len(stamps_ns) or stamp_ns<int(stamps_ns[0]) or stamp_ns>int(stamps_ns[-1]):return None
 return float(np.interp(stamp_ns,np.asarray(stamps_ns,dtype=float),np.asarray(poses)[:,0]))

def motion_slices(rows):
 """Separate measured moving core frames from the test rig's terminal stop."""
 groups={'moving_core':[],'stopped_core':[]};previous=None
 for r in sorted(rows,key=lambda r:int(r['frame'])):
  x=float(r['pose_x']);moving=previous is not None and abs(x-previous)>.001;previous=x
  if r['core'] in [True,'True']:groups['moving_core' if moving else 'stopped_core'].append(r)
 out={}
 for key,rr in groups.items():
  tp=sum(int(r['tp']) for r in rr);fp=sum(int(r['fp']) for r in rr);fn=sum(int(r['fn']) for r in rr)
  out[key]=dict(n=len(rr),tp=tp,fp=fp,fn=fn,recall=tp/(tp+fn) if tp+fn else None,precision=tp/(tp+fp) if tp+fp else None)
 return out

def choose_first_observations(observations):
 """Do not confuse pre-motion recognition with first measured moving hazard."""
 ordered=sorted(observations,key=lambda r:r['output_monotonic']);out={}
 for criterion in ['risk','confirmed']:
  for phase in ['any','moving']:
   out[criterion+'_'+phase]=next((r for r in ordered if r[criterion] and (phase=='any' or r['input_moving'])),None)
 return out

def pose_x_interval(wall_ns,wall_times_ns,poses):
 """Measured native physics samples bound output-time pose; no ROS-clock claim."""
 import numpy as np
 times=np.asarray(wall_times_ns,dtype=np.int64);points=np.asarray(poses,float)
 if len(times)<2 or not np.all(np.diff(times)>0):raise ValueError('strict native monotonic clock required')
 if not np.all(np.diff(points[:,0])>=-1e-7):raise ValueError('monotonic test translation required for bounds')
 if wall_ns<int(times[0]) or wall_ns>int(times[-1]):return None
 j=int(np.searchsorted(times,wall_ns));i=max(0,j-1);j=min(j,len(times)-1)
 x=float(np.interp(wall_ns,times.astype(float),points[:,0]));return dict(estimate_x=x,min_x=float(points[i,0]),max_x=float(points[j,0]),bracket_ns=[int(times[i]),int(times[j])])
