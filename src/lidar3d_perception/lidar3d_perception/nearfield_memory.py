"""Bounded, pose-registered near-field evidence, independent of actuation."""
from collections import deque
from dataclasses import dataclass
import math

import numpy as np


@dataclass
class Observation:
    time_s: float
    wall_s: float
    pose: np.ndarray
    free: np.ndarray
    veto: np.ndarray


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, s], [-s, c]])


def overlap_status(local, origin, resolution, observed):
    """Conservatively test all source grid squares touched by query squares.

    Both grids share the same resolution. After rotation a square spans at
    most three cells per axis. The enclosing rectangle may overcount corners.
    """
    relative = (local - origin) / resolution
    lower = np.floor(relative.min(axis=1) + 1e-8).astype(int)
    upper = np.ceil(relative.max(axis=1) - 1e-8).astype(int) - 1
    width, height = observed.free.shape[::-1]
    all_free = np.ones(len(local), dtype=bool)
    veto = np.zeros(len(local), dtype=bool)
    for dy in range(3):
        for dx in range(3):
            x, y = (lower + [dx, dy]).T
            touched = (x <= upper[:, 0]) & (y <= upper[:, 1])
            inside = (x >= 0) & (x < width) & (y >= 0) & (y < height)
            columns = x.clip(0, width-1)
            rows = y.clip(0, height-1)
            all_free &= ~touched | (inside & observed.free[rows, columns])
            veto |= touched & inside & observed.veto[rows, columns]
    return all_free, veto


class NearFieldMemory:
    # These are simulation research limits and apply in both acquisition time
    # and wall time where applicable.
    max_age_s = 3.0
    silence_s = .45
    confirm_ttl_s = 4.0
    confirm_max_travel_m = 1.10
    stable_s = .70
    long_stop_s = 8.0
    confirmed_area = (-.50, .95, -.55, .55)

    startup_area = (-.50, .60, -.55, .55)

    def __init__(self, *, simulation_cleared_start=False):
        self.startup_pending = simulation_cleared_start
        self.clear()

    def clear(self):
        self.records = deque(maxlen=128)
        self.latest = None
        self.layout = None
        self.stationary = None
        self.manual = None
        self.startup = None
        self.confirm_used = False
        self.long_stop_done = False
        self.status = 'waiting_for_observation'

    @staticmethod
    def _moved(a, b):
        return (float(np.linalg.norm(a[:2]-b[:2])),
                abs(math.remainder(a[2]-b[2], 2*math.pi)))

    def expire(self, wall_s):
        if self.latest is None or wall_s-self.latest.wall_s <= self.silence_s:
            return False
        self.clear()
        self.status = 'sensor_timeout'
        return True

    def confirm(self, wall_s, stamp_ns=None):
        """Explicit human acknowledgement of the bounded area at a stop."""
        current = self.latest
        if current is None or not 0 <= wall_s-current.wall_s <= self.silence_s:
            return False
        if stamp_ns is not None and not 0 <= stamp_ns*1e-9-current.time_s <= self.silence_s:
            return False
        if self.confirm_used or current.time_s-self.stationary.time_s < self.stable_s:
            return False
        if wall_s-self.stationary.wall_s < self.stable_s:
            return False
        self.startup = None
        self.manual = (current.pose.copy(), current.time_s, wall_s)
        self.confirm_used = True
        # The human rechecked this fixed area now. Preserve the latest veto
        # and all future vetoes, not earlier observations from before the check.
        self.records.clear()
        self.records.append(current)
        return True

    def update(self, grid, veto, pose, stamp_ns, wall_s, *, reliable=True):
        shape = grid['height'], grid['width']
        layout = (*shape, float(grid['resolution']), *grid['origin'][:2])
        values = np.asarray(grid['data']).reshape(shape).copy()
        blocked = np.asarray(veto, dtype=bool).reshape(shape) | (values == 100)
        values[(values == 0) & blocked] = -1
        pose = np.asarray(pose if pose is not None else [np.nan]*3, dtype=float)
        if not reliable or pose.shape != (3,) or not np.isfinite(pose).all():
            self.clear()
            self.status = 'invalid_pose_or_scan'
            values[values == 0] = -1
            return self._output(grid, values)
        time_s = stamp_ns * 1e-9
        previous = self.latest
        self.status = 'observing'
        if previous is not None:
            dt = time_s-previous.time_s
            dw = wall_s-previous.wall_s
            distance, yaw = self._moved(pose, previous.pose)
            if (layout != self.layout or not 0 < dt <= self.silence_s or
                    not 0 <= dw <= self.silence_s or distance > .045 + 1.25*dt or
                    yaw > .08 + 1.5*dt):
                self.clear()
                self.status = 'pose_or_time_discontinuity'

        record = Observation(time_s, wall_s, pose, values == 0, blocked)
        if self.startup_pending:
            self.startup_pending = False
            # The generated scene specifies the spawn pose, not a moving
            # clearance zone centered on whichever scan arrives first.
            if 0 < time_s <= 2.0 and np.linalg.norm(pose[:2]) <= .015 and abs(pose[2]) <= .02:
                self.startup = (np.zeros(3), time_s, wall_s)
        # Timers keep the original acquisition time even when points are
        # repeatedly republished from memory.
        moved = self.stationary is None or any(
            change > limit for change, limit in zip(self._moved(pose,self.stationary.pose), (.015,.04)))
        if moved:
            self.stationary = record
            self.long_stop_done = False
        elif not self.long_stop_done and min(time_s-self.stationary.time_s,
                                             wall_s-self.stationary.wall_s) >= self.long_stop_s:
            self.records.clear()
            self.manual = None
            self.startup = None
            self.confirm_used = False
            self.long_stop_done = True
            self.status = 'long_stop'
        self.latest, self.layout = record, layout

        for kind in ('manual', 'startup'):
            clearance = getattr(self, kind)
            if clearance is not None:
                origin_pose, acquired, acknowledged = clearance
                travel, _ = self._moved(pose, origin_pose)
                if (max(time_s-acquired, wall_s-acknowledged) > self.confirm_ttl_s or
                        travel > self.confirm_max_travel_m):
                    setattr(self, kind, None)

        has_clearance = self.manual is not None or self.startup is not None
        keep_s = self.confirm_ttl_s if has_clearance else self.max_age_s
        while self.records and self._age(record, self.records[0]) > keep_s:
            self.records.popleft()
        # Only direct evidence goes into the record. The output of the
        # history/manual layers can never renew itself.
        result = self._compose(grid, values, record)
        if len(self.records) == self.records.maxlen:
            # Retaining a manual patch without all later vetoes is unsafe.
            self.manual = None
            self.startup = None
        self.records.append(record)
        return result

    @staticmethod
    def _age(current, older):
        return max(current.time_s-older.time_s, current.wall_s-older.wall_s)

    def _compose(self, grid, values, current):
        origin = np.asarray(grid['origin'][:2])
        resolution = grid['resolution']
        _, limit_x, _, _ = self.confirmed_area
        i = np.arange(grid['width'])
        in_near_field = origin[0] + (i+1)*resolution <= limit_x+1e-8
        j, i = np.nonzero((values == -1) & ~current.veto & in_near_field[None, :])
        if not len(i):
            return self._output(grid,values)
        corners = origin + (np.column_stack((i,j))[:,None,:] +
                            np.array([[0,0],[1,0],[0,1],[1,1]])) * resolution
        world = corners @ rotation(current.pose[2]) + current.pose[:2]
        remaining = np.ones(len(i), dtype=bool)
        from_history = np.zeros(len(i), dtype=bool)
        from_manual = np.zeros(len(i), dtype=bool)
        for old in reversed(self.records):
            idx = np.flatnonzero(remaining)
            if not len(idx):
                break
            local = (world[idx]-old.pose[:2]) @ rotation(-old.pose[2])
            free, veto = overlap_status(local,origin,resolution,old)
            if self._age(current,old) > self.max_age_s:
                free[:] = False
            from_history[idx[free & ~veto]] = True
            remaining[idx[free | veto]] = False
        from_startup = np.zeros(len(i), dtype=bool)
        for clearance, bounds, fill in ((self.manual, self.confirmed_area, from_manual),
                                        (self.startup, self.startup_area, from_startup)):
            if clearance is None:
                continue
            pose, _, _ = clearance
            local = (world-pose[:2]) @ rotation(-pose[2])
            lo, hi = local.min(axis=1), local.max(axis=1)
            back, front, right, left = bounds
            fill[:] = remaining & (lo[:,0] >= back-1e-8) & (hi[:,0] <= front+1e-8) & (
                lo[:,1] >= right-1e-8) & (hi[:,1] <= left+1e-8)
        filled = from_history | from_manual | from_startup
        values[j[filled],i[filled]] = 0
        return self._output(grid,values,int(from_history.sum()),int(from_manual.sum()),int(from_startup.sum()))

    def _output(self,grid,values,history=0,manual=0,startup=0):
        return dict(grid,data=values.ravel().tolist(),history_cells=history,
                    manual_cells=manual,startup_cells=startup,memory_status=self.status)
