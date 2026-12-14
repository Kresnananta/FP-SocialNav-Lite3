"""2D/3D constant-velocity Kalman filter and lifecycle manager for tracked humans."""

import math
from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional, Tuple

import numpy as np


@dataclass
class TrackedPersonState:
    """Filtered 3D person state in global/odom planar coordinates."""

    track_id: int
    x: float
    y: float
    z: float
    vx: float
    vy: float
    heading: float
    speed: float
    confidence: float
    is_stationary: bool
    hits: int
    coasting_sec: float


class _KalmanTrack3D:
    """Constant-velocity 4-state Kalman filter [px, py, vx, vy] with smoothed z."""

    def __init__(
        self,
        track_id: int,
        x: float,
        y: float,
        z: float,
        confidence: float,
        stamp_sec: float,
        meas_std: float,
        accel_std: float,
        max_speed: float,
        stationary_thresh: float,
        max_jump_dist: float,
    ):
        self.track_id = int(track_id)
        self.pz = float(z)
        self.confidence = float(confidence)
        self.last_seen_time = float(stamp_sec)
        self.hits = 1
        self.heading = 0.0

        self.meas_std = float(meas_std)
        self.accel_std = float(accel_std)
        self.max_speed = float(max_speed)
        self.stationary_thresh = float(stationary_thresh)
        self.max_jump_dist = float(max_jump_dist)

        self.state = np.array([float(x), float(y), 0.0, 0.0], dtype=np.float64)
        self.P = np.diag([meas_std**2, meas_std**2, 1.0, 1.0])
        self.H = np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]], dtype=np.float64)
        self.R = np.diag([meas_std**2, meas_std**2])

    def predict(self, dt: float) -> None:
        dt = float(max(1e-3, min(0.5, dt)))
        F = np.array(
            [
                [1.0, 0.0, dt, 0.0],
                [0.0, 1.0, 0.0, dt],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        dt2 = dt * dt
        dt3 = dt2 * dt
        dt4 = dt2 * dt2
        q_var = self.accel_std**2
        q_1d = np.array([[0.25 * dt4, 0.5 * dt3], [0.5 * dt3, dt2]], dtype=np.float64) * q_var
        Q = np.zeros((4, 4), dtype=np.float64)
        Q[0:2, 0:2] = [[q_1d[0, 0], 0.0], [0.0, q_1d[0, 0]]]
        Q[0:2, 2:4] = [[q_1d[0, 1], 0.0], [0.0, q_1d[0, 1]]]
        Q[2:4, 0:2] = [[q_1d[1, 0], 0.0], [0.0, q_1d[1, 0]]]
        Q[2:4, 2:4] = [[q_1d[1, 1], 0.0], [0.0, q_1d[1, 1]]]

        self.state = F @ self.state
        self.P = F @ self.P @ F.T + Q

    def damp_velocity_on_coast(self, factor: float = 0.92) -> None:
        self.state[2] *= factor
        self.state[3] *= factor

    def update(self, x: float, y: float, z: float, confidence: float, stamp_sec: float, dt: float) -> None:
        z_meas = np.array([float(x), float(y)], dtype=np.float64)
        innov = z_meas - self.H @ self.state
        dist = float(np.hypot(innov[0], innov[1]))

        # Reject sudden depth outliers on established tracks to avoid velocity spikes
        if self.hits >= 2 and dt < 0.5 and dist > self.max_jump_dist:
            return

        S = self.H @ self.P @ self.H.T + self.R
        K = self.P @ self.H.T @ np.linalg.inv(S)
        self.state = self.state + K @ innov
        I = np.eye(4, dtype=np.float64)
        self.P = (I - K @ self.H) @ self.P

        # Clamp velocity magnitude to physically plausible walking speeds
        speed = float(np.hypot(self.state[2], self.state[3]))
        if speed > self.max_speed and speed > 1e-6:
            scale = self.max_speed / speed
            self.state[2] *= scale
            self.state[3] *= scale

        self.pz = 0.7 * self.pz + 0.3 * float(z)
        self.confidence = float(confidence)
        self.last_seen_time = float(stamp_sec)
        self.hits += 1

        speed_post = float(np.hypot(self.state[2], self.state[3]))
        if speed_post >= self.stationary_thresh:
            self.heading = math.atan2(self.state[3], self.state[2])

    def to_state(self, now_sec: float) -> TrackedPersonState:
        vx = float(self.state[2])
        vy = float(self.state[3])
        speed = float(math.hypot(vx, vy))
        is_stationary = speed < self.stationary_thresh
        heading = self.heading if is_stationary else math.atan2(vy, vx)
        return TrackedPersonState(
            track_id=self.track_id,
            x=float(self.state[0]),
            y=float(self.state[1]),
            z=float(self.pz),
            vx=0.0 if is_stationary else vx,
            vy=0.0 if is_stationary else vy,
            heading=float(heading),
            speed=0.0 if is_stationary else speed,
            confidence=self.confidence,
            is_stationary=is_stationary,
            hits=self.hits,
            coasting_sec=max(0.0, float(now_sec - self.last_seen_time)),
        )


class KalmanTrackManager3D:
    """Manages 3D person Kalman tracks, confirmation, coasting, and expiration."""

    def __init__(
        self,
        min_confirm_hits: int = 3,
        coast_timeout: float = 0.8,
        tentative_timeout: float = 0.35,
        meas_std: float = 0.18,
        accel_std: float = 1.0,
        max_speed: float = 2.5,
        stationary_thresh: float = 0.20,
        max_jump_dist: float = 1.2,
    ):
        self.min_confirm_hits = int(min_confirm_hits)
        self.coast_timeout = float(coast_timeout)
        self.tentative_timeout = float(tentative_timeout)
        self.meas_std = float(meas_std)
        self.accel_std = float(accel_std)
        self.max_speed = float(max_speed)
        self.stationary_thresh = float(stationary_thresh)
        self.max_jump_dist = float(max_jump_dist)

        self._tracks: Dict[int, _KalmanTrack3D] = {}
        self._last_timestamp: Optional[float] = None

    def reset(self) -> None:
        self._tracks.clear()
        self._last_timestamp = None

    def update(
        self,
        timestamp_sec: float,
        measurements: Iterable[Tuple[int, float, float, float, float]],
    ) -> List[TrackedPersonState]:
        """Step all tracks to timestamp_sec and update with (track_id, x, y, z, conf)."""
        now = float(timestamp_sec)
        if self._last_timestamp is not None and now + 1.0 < self._last_timestamp:
            # Handle rosbag --loop time jump backward cleanly
            self.reset()

        dt = 0.05 if self._last_timestamp is None else max(0.005, min(0.5, now - self._last_timestamp))
        self._last_timestamp = now

        for track in self._tracks.values():
            track.predict(dt)

        updated_ids = set()
        for track_id, x, y, z, conf in measurements:
            tid = int(track_id)
            updated_ids.add(tid)
            if tid in self._tracks:
                self._tracks[tid].update(x, y, z, conf, now, dt)
            else:
                self._tracks[tid] = _KalmanTrack3D(
                    track_id=tid,
                    x=x,
                    y=y,
                    z=z,
                    confidence=conf,
                    stamp_sec=now,
                    meas_std=self.meas_std,
                    accel_std=self.accel_std,
                    max_speed=self.max_speed,
                    stationary_thresh=self.stationary_thresh,
                    max_jump_dist=self.max_jump_dist,
                )

        # Gently damp velocities on coasting tracks and expire stale tracks
        to_delete = []
        for tid, track in self._tracks.items():
            if tid not in updated_ids:
                track.damp_velocity_on_coast()
            age_lost = now - track.last_seen_time
            limit = self.coast_timeout if track.hits >= self.min_confirm_hits else self.tentative_timeout
            if age_lost > limit:
                to_delete.append(tid)
        for tid in to_delete:
            del self._tracks[tid]

        out = [
            track.to_state(now)
            for track in self._tracks.values()
            if track.hits >= self.min_confirm_hits
        ]
        out.sort(key=lambda s: s.track_id)
        return out
