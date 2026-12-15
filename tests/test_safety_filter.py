"""Unit tests for SafetyVelocityFilter and ROS AnyMsg health payload decoder."""

import math
import struct

from lite3_social_nav.safety_filter import (
    SafetyFilterConfig,
    SafetyVelocityFilter,
    Twist2D,
    decode_alive_payload,
)


def _step_until_settled(flt: SafetyVelocityFilter, cmd: Twist2D, start_t: float, steps: int = 30, dt: float = 0.05):
    t = start_t
    dec = None
    for _ in range(steps):
        flt.update_cmd(cmd, t)
        dec = flt.step(t)
        t += dt
    return dec, t


def test_velocity_clamping_limits():
    flt = SafetyVelocityFilter(SafetyFilterConfig(max_ax=10.0, max_ay=10.0, max_awz=10.0))
    dec, _ = _step_until_settled(flt, Twist2D(vx=1.5, vy=0.9, wz=2.5), start_t=10.0, steps=10)
    assert dec.state == "CLAMPED"
    assert dec.clamped is True
    assert math.isclose(dec.twist.vx, 0.35, abs_tol=1e-6)
    assert math.isclose(dec.twist.vy, 0.20, abs_tol=1e-6)
    assert math.isclose(dec.twist.wz, 0.50, abs_tol=1e-6)

    # Reverse & negative axes clamping
    dec2, _ = _step_until_settled(flt, Twist2D(vx=-1.0, vy=-0.8, wz=-1.2), start_t=12.0, steps=10)
    assert dec2.state == "CLAMPED"
    assert math.isclose(dec2.twist.vx, -0.20, abs_tol=1e-6)
    assert math.isclose(dec2.twist.vy, -0.20, abs_tol=1e-6)
    assert math.isclose(dec2.twist.wz, -0.50, abs_tol=1e-6)

    # Nominal in-range command is not marked CLAMPED
    dec3, _ = _step_until_settled(flt, Twist2D(vx=0.20, vy=-0.05, wz=0.10), start_t=14.0, steps=10)
    assert dec3.state == "OK"
    assert dec3.clamped is False


def test_slew_rate_acceleration_limiter():
    cfg = SafetyFilterConfig(max_vx=0.35, max_ax=0.50, max_vy=0.20, max_ay=0.35, max_wz=0.50, max_awz=0.80)
    flt = SafetyVelocityFilter(cfg)

    t = 100.0
    dt = 0.05
    prev_vx = 0.0
    for k in range(25):
        flt.update_cmd(Twist2D(vx=0.35, vy=0.20, wz=0.50), t)
        dec = flt.step(t)
        assert dec.twist.vx - prev_vx <= cfg.max_ax * dt + 1e-6
        prev_vx = dec.twist.vx
        if k == 0:
            assert dec.slew_limited is True
            assert math.isclose(dec.twist.vx, 0.025, abs_tol=1e-6)
        t += dt

    assert math.isclose(prev_vx, 0.35, abs_tol=1e-6)

    # Zero target decelerates smoothly using stop_decel_multiplier
    dec_stop = flt.step(t)  # cmd updated just before at t - dt (within 0.3s)
    flt.update_cmd(Twist2D(0.0, 0.0, 0.0), t)
    dec_stop = flt.step(t + dt)
    assert math.isclose(dec_stop.twist.vx, 0.35 - (cfg.max_ax * cfg.stop_decel_multiplier * dt), abs_tol=1e-6)


def test_watchdog_timeout_immediate_stop():
    flt = SafetyVelocityFilter(SafetyFilterConfig(cmd_timeout=0.30, max_ax=5.0))
    dec, t = _step_until_settled(flt, Twist2D(vx=0.30, vy=0.10, wz=0.20), start_t=10.0, steps=10, dt=0.05)
    assert math.isclose(dec.twist.vx, 0.30, abs_tol=1e-6)

    # 0.25s since last command -> still active
    dec_ok = flt.step(t + 0.15)
    assert not dec_ok.hard_stopped

    # > 0.30s since last command -> immediate zero, bypassing slew-rate
    dec_to = flt.step(t + 0.40)
    assert dec_to.hard_stopped is True
    assert dec_to.state == "WATCHDOG_TIMEOUT"
    assert dec_to.twist == Twist2D(0.0, 0.0, 0.0)


def test_intimate_zone_hard_brake_and_recovery():
    flt = SafetyVelocityFilter(
        SafetyFilterConfig(
            max_ax=1.0,
            enable_intimate_brake=True,
            intimate_brake_radius=0.55,
            intimate_all_around_radius=0.45,
            intimate_front_half_angle_deg=75.0,
            tracks_timeout=1.0,
        )
    )
    dec, t = _step_until_settled(flt, Twist2D(vx=0.30), start_t=20.0, steps=15, dt=0.05)
    assert math.isclose(dec.twist.vx, 0.30, abs_tol=1e-6)

    # Person behind at 0.50m (outside +-75 deg front sector, > 0.45m all-around) -> allowed
    flt.update_humans_in_base_frame([(-0.50, 0.0)], t)
    flt.update_cmd(Twist2D(vx=0.30), t)
    dec_rear = flt.step(t)
    assert dec_rear.hard_stopped is False
    assert math.isclose(dec_rear.min_human_dist, 0.50, abs_tol=1e-6)

    # Person in front sector at 0.50m (< 0.55m) -> immediate INTIMATE_BRAKE
    t += 0.05
    flt.update_humans_in_base_frame([(0.50, 0.0)], t)
    flt.update_cmd(Twist2D(vx=0.30), t)
    dec_front = flt.step(t)
    assert dec_front.hard_stopped is True
    assert dec_front.state == "INTIMATE_BRAKE"
    assert dec_front.twist == Twist2D(0.0, 0.0, 0.0)

    # Person right beside/behind at 0.40m (< 0.45m all-around) -> INTIMATE_BRAKE
    t += 0.05
    flt.update_humans_in_base_frame([(-0.40, 0.0)], t)
    flt.update_cmd(Twist2D(vx=0.30), t)
    dec_all = flt.step(t)
    assert dec_all.state == "INTIMATE_BRAKE"

    # Person moves away to 1.2m -> recovers cleanly starting ramp from 0.0
    t += 0.05
    flt.update_humans_in_base_frame([(1.20, 0.0)], t)
    flt.update_cmd(Twist2D(vx=0.30), t)
    dec_rec = flt.step(t)
    assert dec_rec.state == "OK"
    assert 0.0 < dec_rec.twist.vx <= 0.06  # ramped from zero after hard stop

    # Stale tracks (> tracks_timeout) no longer block
    t += 0.05
    flt.update_humans_in_base_frame([(0.48, 0.0)], t)
    t_stale = t + 1.2
    flt.update_cmd(Twist2D(vx=0.25), t_stale)
    dec_stale = flt.step(t_stale)
    assert dec_stale.state == "OK"


def test_sensor_health_monitoring():
    # Explicit False stops even when require_sensor_health=False
    flt = SafetyVelocityFilter(SafetyFilterConfig(require_sensor_health=False, max_ax=10.0))
    dec, t = _step_until_settled(flt, Twist2D(vx=0.25), start_t=5.0, steps=10)
    assert dec.state == "OK"

    flt.update_sensor_status("lidar", False, t)
    flt.update_cmd(Twist2D(vx=0.25), t)
    dec_fault = flt.step(t)
    assert dec_fault.state == "SENSOR_FAULT"
    assert dec_fault.twist == Twist2D(0.0, 0.0, 0.0)

    # Strict mode requires all configured sensors alive and fresh
    flt_strict = SafetyVelocityFilter(
        SafetyFilterConfig(require_sensor_health=True, sensor_timeout=1.0, max_ax=10.0)
    )
    flt_strict.update_cmd(Twist2D(vx=0.20), 10.0)
    assert flt_strict.step(10.0).state == "SENSOR_FAULT"  # missing sensors

    for name in ("realsense", "lidar", "odom"):
        flt_strict.update_sensor_status(name, True, 10.05)
    flt_strict.update_cmd(Twist2D(vx=0.20), 10.05)
    assert flt_strict.step(10.05).state == "OK"

    # Stale sensor (> 1.0s) triggers SENSOR_FAULT again
    flt_strict.update_cmd(Twist2D(vx=0.20), 11.20)
    assert flt_strict.step(11.20).state == "SENSOR_FAULT"


def test_estop_and_non_finite_sanitization():
    flt = SafetyVelocityFilter(SafetyFilterConfig(max_ax=10.0))
    dec, t = _step_until_settled(flt, Twist2D(vx=0.25), start_t=1.0, steps=10)
    assert math.isclose(dec.twist.vx, 0.25, abs_tol=1e-6)

    flt.set_estop(True)
    flt.update_cmd(Twist2D(vx=0.25), t)
    dec_e = flt.step(t)
    assert dec_e.state == "ESTOP"
    assert dec_e.twist == Twist2D(0.0, 0.0, 0.0)

    flt.set_estop(False)
    t += 0.05
    flt.update_cmd(Twist2D(vx=float("nan"), vy=0.1, wz=0.0), t)
    dec_nan = flt.step(t)
    assert dec_nan.state == "NON_FINITE_CMD"
    assert dec_nan.twist == Twist2D(0.0, 0.0, 0.0)


def test_backward_clock_jump_resets_safely():
    flt = SafetyVelocityFilter(SafetyFilterConfig(max_ax=10.0))
    dec, _ = _step_until_settled(flt, Twist2D(vx=0.30), start_t=50.0, steps=10)
    assert math.isclose(dec.twist.vx, 0.30, abs_tol=1e-6)

    dec_jump = flt.step(10.0)
    assert dec_jump.state == "WATCHDOG_TIMEOUT"
    assert dec_jump.twist == Twist2D(0.0, 0.0, 0.0)


def test_decode_alive_anymsg_payloads():
    assert decode_alive_payload("std_msgs/Bool", struct.pack("<B", 1)) is True
    assert decode_alive_payload("std_msgs/Bool", struct.pack("<B", 0)) is False
    assert decode_alive_payload("std_msgs/Int8", struct.pack("<B", 1)) is True
    assert decode_alive_payload("std_msgs/Int32", struct.pack("<I", 0)) is False
    assert decode_alive_payload("std_msgs/Int32", struct.pack("<I", 1)) is True

    ok_bytes = b"alive"
    assert decode_alive_payload("std_msgs/String", struct.pack("<I", len(ok_bytes)) + ok_bytes) is True
    bad_bytes = b"false"
    assert decode_alive_payload("std_msgs/String", struct.pack("<I", len(bad_bytes)) + bad_bytes) is False
    assert decode_alive_payload("unknown/Msg", b"\x01") is None
