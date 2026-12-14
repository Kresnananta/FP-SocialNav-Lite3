"""Unit tests for 2D/3D Kalman velocity estimator and track lifecycle manager."""

import numpy as np

from lite3_social_nav.kalman_tracker_3d import KalmanTrackManager3D


def test_constant_velocity_convergence():
    rng = np.random.default_rng(42)
    mgr = KalmanTrackManager3D(min_confirm_hits=3, coast_timeout=0.8, stationary_thresh=0.20)

    true_vx, true_vy = -0.80, 0.20
    dt = 1.0 / 15.0
    states = []
    for k in range(30):
        t = 100.0 + k * dt
        mx = 4.0 + true_vx * (k * dt) + float(rng.normal(0.0, 0.03))
        my = 0.5 + true_vy * (k * dt) + float(rng.normal(0.0, 0.03))
        states = mgr.update(t, [(1, mx, my, 0.4, 0.90)])
        if k < 2:
            assert states == []

    assert len(states) == 1
    st = states[0]
    assert st.track_id == 1
    assert st.is_stationary is False
    assert abs(st.vx - true_vx) < 0.15
    assert abs(st.vy - true_vy) < 0.15


def test_stationary_human_classification():
    rng = np.random.default_rng(7)
    mgr = KalmanTrackManager3D(min_confirm_hits=3, coast_timeout=0.8, stationary_thresh=0.20)

    states = []
    for k in range(20):
        t = 200.0 + k * 0.067
        mx = 2.0 + float(rng.normal(0.0, 0.04))
        my = -0.3 + float(rng.normal(0.0, 0.04))
        states = mgr.update(t, [(5, mx, my, 0.3, 0.88)])

    assert len(states) == 1
    assert states[0].is_stationary is True
    assert states[0].speed == 0.0


def test_outlier_jump_rejected_and_coasting_expires():
    mgr = KalmanTrackManager3D(
        min_confirm_hits=3,
        coast_timeout=0.8,
        stationary_thresh=0.20,
        max_jump_dist=1.2,
    )

    for k in range(6):
        mgr.update(10.0 + k * 0.1, [(2, 3.0 - 0.5 * (k * 0.1), 0.0, 0.4, 0.9)])

    # Inject a single +3.0 m depth glitch -> should be rejected without velocity spike
    states = mgr.update(10.6, [(2, 5.7, 0.0, 0.4, 0.8)])
    assert len(states) == 1
    assert states[0].speed < 1.5

    # Coasting for 0.6 s (< 0.8 s timeout) keeps track alive
    states_coast = mgr.update(11.2, [])
    assert len(states_coast) == 1
    assert states_coast[0].coasting_sec > 0.5

    # Exceeding coast_timeout (11.5 - 10.5 = 1.0 > 0.8 s) expires track
    states_expired = mgr.update(11.5, [])
    assert states_expired == []


def test_backward_time_jump_resets_tracks():
    mgr = KalmanTrackManager3D(min_confirm_hits=2)
    mgr.update(50.0, [(1, 2.0, 0.0, 0.4, 0.9)])
    s = mgr.update(50.1, [(1, 1.95, 0.0, 0.4, 0.9)])
    assert len(s) == 1

    # Simulated rosbag --loop jump back to t=10.0 -> resets cleanly without crash
    s_reset = mgr.update(10.0, [(1, 3.0, 0.0, 0.4, 0.9)])
    assert s_reset == []
