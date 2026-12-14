"""Lightweight ByteTrack two-stage IoU + 2D Kalman multi-object tracker (NumPy/SciPy)."""

from dataclasses import dataclass
from typing import List, Tuple

import numpy as np
from scipy.optimize import linear_sum_assignment


def _tlbr_to_xywh(tlbr: np.ndarray) -> np.ndarray:
    w = max(1.0, float(tlbr[2] - tlbr[0]))
    h = max(1.0, float(tlbr[3] - tlbr[1]))
    cx = float(tlbr[0]) + 0.5 * w
    cy = float(tlbr[1]) + 0.5 * h
    return np.array([cx, cy, w, h], dtype=np.float64)


def _xywh_to_tlbr(xywh: np.ndarray) -> np.ndarray:
    cx, cy, w, h = float(xywh[0]), float(xywh[1]), max(1.0, float(xywh[2])), max(1.0, float(xywh[3]))
    return np.array([cx - 0.5 * w, cy - 0.5 * h, cx + 0.5 * w, cy + 0.5 * h], dtype=np.float32)


def compute_iou_matrix(boxes_a: np.ndarray, boxes_b: np.ndarray) -> np.ndarray:
    """Compute pairwise IoU matrix between (N, 4) and (M, 4) [x1, y1, x2, y2] boxes."""
    if len(boxes_a) == 0 or len(boxes_b) == 0:
        return np.zeros((len(boxes_a), len(boxes_b)), dtype=np.float32)

    a = boxes_a[:, None, :]
    b = boxes_b[None, :, :]

    inter_x1 = np.maximum(a[..., 0], b[..., 0])
    inter_y1 = np.maximum(a[..., 1], b[..., 1])
    inter_x2 = np.minimum(a[..., 2], b[..., 2])
    inter_y2 = np.minimum(a[..., 3], b[..., 3])

    inter_w = np.maximum(0.0, inter_x2 - inter_x1)
    inter_h = np.maximum(0.0, inter_y2 - inter_y1)
    inter_area = inter_w * inter_h

    area_a = np.maximum(0.0, a[..., 2] - a[..., 0]) * np.maximum(0.0, a[..., 3] - a[..., 1])
    area_b = np.maximum(0.0, b[..., 2] - b[..., 0]) * np.maximum(0.0, b[..., 3] - b[..., 1])
    union = area_a + area_b - inter_area + 1e-6
    return (inter_area / union).astype(np.float32)


@dataclass
class Track2D:
    """Confirmed or tentative 2D image-space person track."""

    track_id: int
    tlbr: np.ndarray
    score: float
    hits: int
    age: int
    time_since_update: int
    is_confirmed: bool


class _KalmanBoxTrack:
    """Constant-velocity 8-state Kalman filter [cx, cy, w, h, vx, vy, vw, vh]."""

    def __init__(self, track_id: int, tlbr: np.ndarray, score: float, min_hits: int):
        self.track_id = int(track_id)
        self.score = float(score)
        self.min_hits = int(min_hits)
        self.hits = 1
        self.age = 1
        self.time_since_update = 0
        self.is_confirmed = self.hits >= self.min_hits

        self.x = np.zeros(8, dtype=np.float64)
        self.x[:4] = _tlbr_to_xywh(tlbr)
        self.P = np.diag([25.0, 25.0, 25.0, 25.0, 100.0, 100.0, 100.0, 100.0])

        self.F = np.eye(8, dtype=np.float64)
        for i in range(4):
            self.F[i, i + 4] = 1.0

        self.H = np.zeros((4, 8), dtype=np.float64)
        self.H[:4, :4] = np.eye(4, dtype=np.float64)

        self.Q = np.diag([4.0, 4.0, 4.0, 4.0, 2.0, 2.0, 1.0, 1.0])
        self.R = np.diag([9.0, 9.0, 16.0, 16.0])

    def predict(self) -> np.ndarray:
        if self.time_since_update > 0:
            # Dampen size velocity during coasting to prevent box collapse/explosion
            self.x[6] *= 0.5
            self.x[7] *= 0.5
        self.x = self.F @ self.x
        self.x[2] = max(4.0, self.x[2])
        self.x[3] = max(4.0, self.x[3])
        self.P = self.F @ self.P @ self.F.T + self.Q
        self.age += 1
        self.time_since_update += 1
        return self.tlbr

    def update(self, tlbr: np.ndarray, score: float) -> None:
        z = _tlbr_to_xywh(tlbr)
        y = z - self.H @ self.x
        S = self.H @ self.P @ self.H.T + self.R
        K = self.P @ self.H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.x[2] = max(4.0, self.x[2])
        self.x[3] = max(4.0, self.x[3])
        I = np.eye(8, dtype=np.float64)
        self.P = (I - K @ self.H) @ self.P

        self.score = float(score)
        self.hits += 1
        self.time_since_update = 0
        if self.hits >= self.min_hits:
            self.is_confirmed = True

    @property
    def tlbr(self) -> np.ndarray:
        return _xywh_to_tlbr(self.x[:4])

    def to_public(self) -> Track2D:
        return Track2D(
            track_id=self.track_id,
            tlbr=self.tlbr.copy(),
            score=self.score,
            hits=self.hits,
            age=self.age,
            time_since_update=self.time_since_update,
            is_confirmed=self.is_confirmed,
        )


class ByteTracker:
    """Two-stage ByteTrack association keeping persistent person IDs across brief occlusion."""

    def __init__(
        self,
        track_high_thresh: float = 0.45,
        track_low_thresh: float = 0.15,
        new_track_thresh: float = 0.50,
        match_thresh: float = 0.30,
        second_match_thresh: float = 0.35,
        track_buffer: int = 20,
        min_hits: int = 2,
    ):
        self.track_high_thresh = float(track_high_thresh)
        self.track_low_thresh = float(track_low_thresh)
        self.new_track_thresh = float(new_track_thresh)
        self.match_thresh = float(match_thresh)
        self.second_match_thresh = float(second_match_thresh)
        self.track_buffer = int(track_buffer)
        self.min_hits = int(min_hits)

        self._next_id = 1
        self._tracks: List[_KalmanBoxTrack] = []

    def _associate(
        self,
        tracks: List[_KalmanBoxTrack],
        dets: np.ndarray,
        iou_threshold: float,
    ) -> Tuple[List[Tuple[int, int]], List[int], List[int]]:
        if not tracks or len(dets) == 0:
            return [], list(range(len(tracks))), list(range(len(dets)))

        track_boxes = np.stack([t.tlbr for t in tracks], axis=0)
        iou = compute_iou_matrix(track_boxes, dets[:, :4])
        cost = 1.0 - iou
        row_ind, col_ind = linear_sum_assignment(cost)

        matches: List[Tuple[int, int]] = []
        matched_t = set()
        matched_d = set()
        for r, c in zip(row_ind, col_ind):
            if iou[r, c] >= iou_threshold:
                matches.append((int(r), int(c)))
                matched_t.add(int(r))
                matched_d.add(int(c))

        unmatched_t = [i for i in range(len(tracks)) if i not in matched_t]
        unmatched_d = [j for j in range(len(dets)) if j not in matched_d]
        return matches, unmatched_t, unmatched_d

    def update(self, detections: np.ndarray) -> List[Track2D]:
        """Update tracker with (M, 5) [x1, y1, x2, y2, score] and return confirmed active tracks."""
        if detections is None or len(detections) == 0:
            dets = np.empty((0, 5), dtype=np.float32)
        else:
            dets = np.asarray(detections, dtype=np.float32).reshape(-1, 5)

        for t in self._tracks:
            t.predict()

        high_mask = dets[:, 4] >= self.track_high_thresh if len(dets) else np.zeros((0,), dtype=bool)
        low_mask = (
            (dets[:, 4] >= self.track_low_thresh) & (~high_mask)
            if len(dets)
            else np.zeros((0,), dtype=bool)
        )
        high_dets = dets[high_mask]
        low_dets = dets[low_mask]

        # Prioritize currently active (recently seen) tracks, then coasting tracks in Stage 1
        active_tracks = [t for t in self._tracks if t.time_since_update <= 1]
        lost_tracks = [t for t in self._tracks if t.time_since_update > 1]
        stage1_pool = active_tracks + lost_tracks

        matches1, unm_t1_idx, unm_d1_idx = self._associate(
            stage1_pool, high_dets, self.match_thresh
        )
        for ti, di in matches1:
            stage1_pool[ti].update(high_dets[di, :4], float(high_dets[di, 4]))

        # Stage 2: Rescue unmatched active tracks using low-confidence detections
        rem_active = [
            stage1_pool[i]
            for i in unm_t1_idx
            if stage1_pool[i].time_since_update == 1
        ]
        matches2, _, _ = self._associate(rem_active, low_dets, self.second_match_thresh)
        for ti, di in matches2:
            rem_active[ti].update(low_dets[di, :4], float(low_dets[di, 4]))

        # Spawn new tracks from unmatched high-score detections
        for di in unm_d1_idx:
            score = float(high_dets[di, 4])
            if score >= self.new_track_thresh:
                self._tracks.append(
                    _KalmanBoxTrack(
                        self._next_id,
                        high_dets[di, :4],
                        score,
                        min_hits=self.min_hits,
                    )
                )
                self._next_id += 1

        # Prune expired tracks
        self._tracks = [t for t in self._tracks if t.time_since_update <= self.track_buffer]

        # Return confirmed tracks updated in the current frame
        return [
            t.to_public()
            for t in self._tracks
            if t.is_confirmed and t.time_since_update == 0
        ]
