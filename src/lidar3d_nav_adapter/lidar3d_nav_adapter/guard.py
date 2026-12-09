"""Conservative speed filter for the independent simulated wheelchair."""
from bisect import bisect_left
import math

import numpy as np

from lidar3d_perception.corridor_advice import assess_corridor

MAX_AGE_S = .30
MAX_SPEED = .25
MAX_CURVATURE = 1.6


def aligned_stamp_age(pose_stamp, evidence_stamp):
    """All three samples use the Gazebo physics clock at acquisition."""
    delta = (pose_stamp-evidence_stamp)*1e-9
    return max(0.,delta) if pose_stamp>0 and evidence_stamp>0 and -.035 <= delta <= MAX_AGE_S else None


def relative_pose(pose, reference):
    dx, dy = pose[0]-reference[0], pose[1]-reference[1]
    c, s = math.cos(reference[2]), math.sin(reference[2])
    return c*dx+s*dy, -s*dx+c*dy, math.remainder(pose[2]-reference[2], 2*math.pi)


def interpolate_pose(history, stamp):
    i = bisect_left(history, stamp, key=lambda sample: sample[0])
    if i < len(history) and history[i][0] == stamp:
        return history[i][1]
    if i == 0 or i == len(history):
        return None
    before, left = history[i-1]
    after, right = history[i]
    if after-before > 45_000_000:
        return None
    weight = (stamp-before)/(after-before)
    delta_yaw = math.remainder(right[2]-left[2], 2*math.pi)
    return (left[0]+weight*(right[0]-left[0]), left[1]+weight*(right[1]-left[1]),
            math.remainder(left[2]+weight*delta_yaw, 2*math.pi))


def hazard_in_grid(detection, acquisition):
    x, y, yaw = acquisition
    c, s = math.cos(yaw), math.sin(yaw)
    px, py, pz = detection['center']
    sx, sy, sz = detection['size']
    return dict(center=[x+c*px-s*py, y+s*px+c*py, pz],
                size=[abs(c)*sx+abs(s)*sy, abs(s)*sx+abs(c)*sy, sz])


def hazard_overlay(grid, detections, padding):
    values = np.asarray(grid['data'], dtype=np.int16).reshape(grid['height'], grid['width']).copy()
    resolution = grid['resolution']
    origin = np.asarray(grid['origin'][:2])
    for d in detections:
        center = np.asarray(d['center'][:2])
        half = np.maximum(.025,np.asarray(d['size'][:2])/2) + padding
        if not np.isfinite(center).all() or not np.isfinite(half).all():
            raise ValueError('malformed hazard bound')
        lo = np.floor((center-half-origin)/resolution).astype(int)
        hi = np.floor((center+half-origin)/resolution).astype(int)+1
        lo = np.clip(lo,0,[grid['width'],grid['height']])
        hi = np.clip(hi,0,[grid['width'],grid['height']])
        values[lo[1]:hi[1],lo[0]:hi[0]] = 100
    return dict(grid,data=values.ravel())


def guard_request(*, grid, detections, ground_reliable, current_speed, requested_v,
                  requested_w, input_age_s,
                  vehicle_in_grid=None, far_in_grid=None):
    def stop(reason):
        return dict(linear=0.,angular=0.,action='stop',reason=reason,confirmed_distance_m=0.)

    if grid is None or not ground_reliable:
        return stop('missing_evidence')
    if not np.isfinite([current_speed,requested_v,requested_w,input_age_s]).all():
        return stop('invalid_input')
    if not 0 <= input_age_s <= MAX_AGE_S:
        return stop('stale_evidence')
    if not 0 <= current_speed <= MAX_SPEED+.01:
        return stop('speed_outside_model')
    if requested_v <= 0 or abs(requested_w) > MAX_CURVATURE*requested_v:
        return stop('maneuver_outside_model')

    speed = min(requested_v,MAX_SPEED)
    curvature = requested_w/requested_v
    progress = np.arange(0.,.951,.025)
    if abs(curvature)<1e-8:
        path = np.column_stack((progress,np.zeros_like(progress),np.zeros_like(progress)))
    else:
        yaw = curvature*progress
        path = np.column_stack((np.sin(yaw)/curvature, (1.-np.cos(yaw))/curvature, yaw))
    if vehicle_in_grid is not None:
        x, y, yaw = vehicle_in_grid
        c, s = math.cos(yaw), math.sin(yaw)
        path[:, :2] = path[:, :2] @ np.array([[c,s],[-s,c]]) + [x,y]
        path[:, 2] += yaw
        detections = [hazard_in_grid(d,far_in_grid) for d in detections]
    margin = .05
    try:
        combined = hazard_overlay(grid,detections,.025)
        advice = assess_corridor(grid=combined,path=path,current_speed=current_speed,
                                 requested_speed=speed,age_s=input_age_s,max_age_s=MAX_AGE_S,
                                 reaction_s=.45,brake_m_s2=.60,stop_margin_m=.30,
                                 front_m=.30,rear_m=.35,width_m=.70,pose_margin_m=margin,
                                 oriented_footprint=True)
    except (TypeError,ValueError,OverflowError):
        return stop('invalid_geometry')
    limit = advice['speed_limit_m_s']
    return dict(advice,linear=limit,angular=limit*curvature)
