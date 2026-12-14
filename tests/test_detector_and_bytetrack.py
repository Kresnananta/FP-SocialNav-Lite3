"""Unit tests for YOLO letterbox/postprocess and ByteTrack two-stage association."""

import numpy as np

from lite3_social_nav.byte_tracker import ByteTracker
from lite3_social_nav.yolo_detector import YoloPersonDetector, letterbox


def test_letterbox_and_inverse_box_mapping():
    orig_h, orig_w = 480, 848
    img = np.zeros((orig_h, orig_w, 3), dtype=np.uint8)
    padded, ratio, (pad_w, pad_h) = letterbox(img, (640, 640))
    assert padded.shape == (640, 640, 3)

    det = YoloPersonDetector(model_path=None, input_size=640, conf_thresh=0.15, iou_thresh=0.45)

    # Ground-truth person box in original 848x480 coordinates
    gt_x1, gt_y1, gt_x2, gt_y2 = 220.0, 90.0, 380.0, 410.0
    cx = ((gt_x1 + gt_x2) * 0.5) * ratio + pad_w
    cy = ((gt_y1 + gt_y2) * 0.5) * ratio + pad_h
    bw = (gt_x2 - gt_x1) * ratio
    bh = (gt_y2 - gt_y1) * ratio

    raw = np.zeros((1, 84, 10), dtype=np.float32)
    raw[0, :4, 0] = [cx, cy, bw, bh]
    raw[0, 4, 0] = 0.88  # class 0 = person

    out = det.postprocess(raw, (orig_h, orig_w), ratio, (pad_w, pad_h))
    assert out.shape == (1, 5)
    assert np.allclose(out[0, :4], [gt_x1, gt_y1, gt_x2, gt_y2], atol=1.0)
    assert abs(out[0, 4] - 0.88) < 1e-5


def test_postprocess_filters_non_person_and_runs_nms():
    det = YoloPersonDetector(model_path=None, input_size=640, conf_thresh=0.15, iou_thresh=0.45)
    raw = np.zeros((1, 10, 84), dtype=np.float32)  # transposed (1, N, 84) layout

    # Candidate 0: person high score
    raw[0, 0, :4] = [320, 320, 100, 220]
    raw[0, 0, 4] = 0.90

    # Candidate 1: overlapping duplicate person lower score (should be suppressed by NMS)
    raw[0, 1, :4] = [324, 322, 98, 218]
    raw[0, 1, 4] = 0.65

    # Candidate 2: non-person (e.g. chair = class 56 -> col 60) should be ignored
    raw[0, 2, :4] = [120, 300, 80, 120]
    raw[0, 2, 4 + 56] = 0.95

    # Candidate 3: low-score person (0.20 >= 0.15) kept for ByteTrack Stage 2
    raw[0, 3, :4] = [520, 300, 90, 200]
    raw[0, 3, 4] = 0.20

    out = det.postprocess(raw, (640, 640), 1.0, (0.0, 0.0))
    assert len(out) == 2
    scores = sorted(out[:, 4].tolist(), reverse=True)
    assert abs(scores[0] - 0.90) < 1e-5
    assert abs(scores[1] - 0.20) < 1e-5


def test_bytetrack_stage2_occlusion_rescue_and_multi_person():
    tracker = ByteTracker(
        track_high_thresh=0.45,
        track_low_thresh=0.15,
        new_track_thresh=0.50,
        match_thresh=0.30,
        second_match_thresh=0.30,
        track_buffer=4,
        min_hits=2,
    )

    # Frame 1-2: Two separated people appear and get confirmed IDs
    t1 = tracker.update(np.array([[100, 100, 180, 320, 0.85], [500, 100, 580, 320, 0.82]]))
    assert len(t1) == 0  # min_hits=2

    t2 = tracker.update(np.array([[108, 100, 188, 320, 0.86], [492, 100, 572, 320, 0.84]]))
    assert len(t2) == 2
    id_left = min(t2, key=lambda t: t.tlbr[0]).track_id
    id_right = max(t2, key=lambda t: t.tlbr[0]).track_id
    assert id_left != id_right

    # Frame 3: Left person drops to low confidence (0.22) due to partial occlusion -> rescued!
    t3 = tracker.update(np.array([[116, 100, 196, 320, 0.22], [484, 100, 564, 320, 0.83]]))
    assert len(t3) == 2
    assert min(t3, key=lambda t: t.tlbr[0]).track_id == id_left
    assert max(t3, key=lambda t: t.tlbr[0]).track_id == id_right

    # Frame 4-9: No detections for 6 frames (> track_buffer=4) -> tracks expire cleanly
    for _ in range(6):
        assert tracker.update(np.empty((0, 5), dtype=np.float32)) == []

    # Re-entering person gets a fresh ID > previous IDs
    tracker.update(np.array([[120, 100, 200, 320, 0.90]]))
    t_new = tracker.update(np.array([[124, 100, 204, 320, 0.90]]))
    assert len(t_new) == 1
    assert t_new[0].track_id > max(id_left, id_right)
