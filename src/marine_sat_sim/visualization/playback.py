"""Presentation playback layer: result buffer -> smooth visual timeline. VISUAL POSE ONLY.

The scientific producer (physics process) delivers full-resolution samples in bursts.
A render-rate consumer interpolates a VISUAL POSE between the two bracketing scientific
samples. Nothing here is written to CSV/MAT/metrics/plots; every scientific readout keeps
using the original sample (``row['sample_time_s']``). No extrapolation: when the visual
clock reaches the newest sample, the consumer holds and reports BUFFERING.

Rotations: vessel attitude is interpolated as a quaternion (shortest-path slerp) of the
body->NED ZYX attitude; antenna AZ/EL and target angles use shortest-path angle lerp, so a
359 deg -> 0 deg step never unwinds the long way.
"""
from __future__ import annotations
import bisect
import math
from collections import deque

import numpy as np

LINEAR_KEYS = ('vessel_surge_m', 'vessel_sway_m', 'vessel_heave_m')
ANGLE_KEYS = ('antenna_azimuth_rad', 'antenna_elevation_rad', 'target_azimuth_rad', 'target_elevation_rad')
ATTITUDE_KEYS = ('vessel_roll_rad', 'vessel_pitch_rad', 'vessel_yaw_rad')


def wrap_delta(a, b):
    """Shortest signed angle from a to b (radians)."""
    return (b - a + math.pi) % (2*math.pi) - math.pi


def lerp_angle(a, b, u):
    return a + wrap_delta(a, b)*u


def _quat_from_euler(roll, pitch, yaw):
    cr, sr = math.cos(roll/2), math.sin(roll/2)
    cp, sp = math.cos(pitch/2), math.sin(pitch/2)
    cy, sy = math.cos(yaw/2), math.sin(yaw/2)
    # q = qz(yaw) * qy(pitch) * qx(roll)  (R = Rz Ry Rx)
    return np.array([cy*cp*cr + sy*sp*sr, cy*cp*sr - sy*sp*cr, cy*sp*cr + sy*cp*sr, sy*cp*cr - cy*sp*sr])


def _euler_from_quat(q):
    w, x, y, z = q
    roll = math.atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y))
    pitch = math.asin(max(-1., min(1., 2*(w*y - z*x))))
    yaw = math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
    return roll, pitch, yaw


def slerp(q0, q1, u):
    d = float(np.dot(q0, q1))
    if d < 0:
        q1, d = -q1, -d
    if d > .9995:
        q = q0 + (q1 - q0)*u
        return q/np.linalg.norm(q)
    theta = math.acos(d); s = math.sin(theta)
    return (math.sin((1-u)*theta)*q0 + math.sin(u*theta)*q1)/s


def interpolate_attitude(a, b, u):
    """ZYX attitude between two samples via quaternion slerp; yaw continuity preserved."""
    qa = _quat_from_euler(*(float(a[k]) for k in ATTITUDE_KEYS))
    qb = _quat_from_euler(*(float(b[k]) for k in ATTITUDE_KEYS))
    roll, pitch, yaw = _euler_from_quat(slerp(qa, qb, u))
    # Keep yaw on the unwrapped branch of the earlier sample (no 2*pi jump in readouts).
    base = float(a['vessel_yaw_rad'])
    yaw = base + wrap_delta(base, yaw)
    return roll, pitch, yaw


def visual_row(a, b, u, visual_time):
    """VISUAL POSE between scientific samples a (earlier) and b; scientific fields from a."""
    u = min(1., max(0., float(u)))
    row = dict(a)
    row['sample_time_s'] = float(a['time_s'])
    row['visual_time_s'] = float(visual_time)
    row['visual_interpolated'] = u > 0.
    row['sample_row'] = a  # the untouched scientific sample, for every readout
    if u <= 0. or b is None:
        return row
    for key in LINEAR_KEYS:
        if key in a and key in b:
            row[key] = float(a[key]) + (float(b[key]) - float(a[key]))*u
    if all(k in a and k in b for k in ATTITUDE_KEYS):
        row['vessel_roll_rad'], row['vessel_pitch_rad'], row['vessel_yaw_rad'] = interpolate_attitude(a, b, u)
    for key in ANGLE_KEYS:
        if key in a and key in b:
            row[key] = lerp_angle(float(a[key]), float(b[key]), u)
    row['time_s'] = float(visual_time)
    return row


def bracket(times, t):
    """Index i with times[i] <= t < times[i+1] (clamped) and the fraction u."""
    n = len(times)
    if n == 0:
        return None, 0.
    i = bisect.bisect_right(times, t) - 1
    if i < 0:
        return 0, 0.
    if i >= n - 1:
        return n - 1, 0.
    span = times[i+1] - times[i]
    return i, (t - times[i])/span if span > 0 else 0.


class PlaybackClock:
    """Render-rate visual clock over a growing (live) or complete (replay) buffer.

    LIVE: the visual time follows the newest scientific sample at the measured producer
    rate (real-time factor), lagging by a small buffer so bursty IPC batches never
    reach the screen as steps. On underrun it holds (no extrapolation) -> BUFFERING.
    """
    def __init__(self, min_lag_batches=2.5, resume_lag_batches=1.5, rtf_window_s=4.):
        self.min_lag_batches = min_lag_batches; self.resume_lag_batches = resume_lag_batches
        self.rtf_window_s = rtf_window_s
        self.reset()

    def reset(self):
        self.visual_time = None; self.state = 'IDLE'; self.history = deque(); self.batch_dt = .05
        self.rtf = None; self.rate = 0.; self.last_wall = None; self.newest = None; self.underruns = 0
        self.started_wall = None; self.started_sim = None

    def observe(self, wall, newest_time):
        """Record producer progress (newest scientific time available at wall time)."""
        if newest_time is None:
            return
        if self.newest is not None and newest_time > self.newest + 1e-12:
            step = newest_time - self.newest
            # A step many batches long is an observation gap (the consumer was not called),
            # not a producer batch: it must not inflate the batch estimate.
            if not self.history or step <= 4.*self.batch_dt:
                self.batch_dt = .8*self.batch_dt + .2*step if self.history else step
        if self.newest is None or newest_time != self.newest:
            self.history.append((wall, float(newest_time)))
        self.newest = float(newest_time)
        if self.started_wall is None:
            self.started_wall, self.started_sim = wall, float(newest_time)
        while len(self.history) > 2 and wall - self.history[0][0] > self.rtf_window_s:
            self.history.popleft()
        if len(self.history) >= 2 and self.history[-1][0] > self.history[0][0]:
            (w0, s0), (w1, s1) = self.history[0], self.history[-1]
            self.rtf = (s1 - s0)/max(w1 - w0, 1e-6)

    def resync(self, wall, newest_time, producing=True):
        """Drop a stale visual timeline and restart just behind the newest sample.

        Used when the presentation could not follow the producer for a while (the loop was
        not advanced, or the visual time fell behind the buffered tail). The producer
        measurements (batch size, RTF window, start reference) are kept; only the visual
        time is re-anchored. Still no extrapolation: the restart point is behind ``newest``.
        """
        kept = (self.started_wall, self.started_sim, self.batch_dt, self.rtf, self.history, self.underruns)
        self.reset()
        self.started_wall, self.started_sim, self.batch_dt, self.rtf, self.history, self.underruns = kept
        self.observe(wall, newest_time)
        return self.advance_live(wall, producing=producing)

    def lag_batches(self):
        """Visual lag behind the newest sample in producer batches (None before the first frame)."""
        if self.visual_time is None or self.newest is None:
            return None
        return (self.newest - self.visual_time)/max(self.batch_dt, 1e-9)

    def real_time_factor(self, wall):
        """Measured simulation-time / wall-time of the producer since start (not a target)."""
        if self.started_wall is None or self.newest is None or wall <= self.started_wall:
            return None
        return (self.newest - self.started_sim)/(wall - self.started_wall)

    def advance_live(self, wall, producing=True, paused=False):
        """Return (visual_time, state). State: PLAYING / BUFFERING / PAUSED / COMPLETE."""
        dt = 0. if self.last_wall is None else max(0., min(.25, wall - self.last_wall)); self.last_wall = wall
        if self.newest is None:
            self.state = 'BUFFERING'; return None, self.state
        if self.visual_time is None:
            self.visual_time = self.newest - (self.min_lag_batches*self.batch_dt if producing else 0.)
            self.visual_time = max(self.visual_time, self.started_sim if self.started_sim is not None else 0.)
        if paused:
            self.state = 'PAUSED'; return self.visual_time, self.state
        lag = self.newest - self.visual_time
        target = self.min_lag_batches*self.batch_dt
        if not producing:
            # Producer finished: drain the buffer at the last measured rate, then COMPLETE.
            rate = max(self.rtf or 1., .05)
            self.visual_time = min(self.newest, self.visual_time + rate*dt)
            self.state = 'COMPLETE' if self.visual_time >= self.newest - 1e-12 else 'PLAYING'
            return self.visual_time, self.state
        if self.state == 'BUFFERING' and lag < self.resume_lag_batches*self.batch_dt:
            return self.visual_time, self.state
        rtf = self.rtf if self.rtf else 0.
        # Lag against the *continuous* producer estimate (newest + rtf * time since that
        # batch arrived) so the playback speed does not pulse with each IPC burst.
        since = wall - self.history[-1][0] if self.history else 0.
        expected = self.newest + rtf*min(since, 2*self.batch_dt/max(rtf, 1e-6))
        gain = max(.7, min(1.3, 1. + .25*((expected - self.visual_time) - target)/max(target, 1e-9)))
        alpha = 1. - math.exp(-dt/.8) if dt > 0 else 0.
        self.rate = rtf*gain if self.rate == 0. else self.rate + (rtf*gain - self.rate)*alpha
        candidate = self.visual_time + self.rate*dt
        if candidate >= self.newest - 1e-12:
            self.visual_time = self.newest; self.state = 'BUFFERING'; self.underruns += 1
        else:
            self.visual_time = candidate; self.state = 'PLAYING'
        return self.visual_time, self.state


def live_visual_row(rows, times, t):
    """Visual pose at time t from a buffered list of scientific rows (and their times)."""
    i, u = bracket(times, t)
    if i is None:
        return None
    b = rows[i+1] if i + 1 < len(rows) else None
    return visual_row(rows[i], b, u if b is not None else 0., t if b is not None else rows[i]['time_s'])
