"""Unit tests for SocialForceModifier (directional repulsion, left-passing bias, toggle)."""

import math

from lite3_social_nav.sfm_modifier import (
    HumanInBaseFrame,
    SFMConfig,
    SocialForceModifier,
)


def test_disabled_sfm_is_exact_passthrough():
    mod = SocialForceModifier(SFMConfig(enable_sfm=False))
    h = HumanInBaseFrame(track_id=1, x=1.0, y=0.0, vx=-0.5, vy=0.0, speed=0.5, is_stationary=False)
    res = mod.modify(0.32, -0.05, 0.12, [h])
    assert res.active is False
    assert math.isclose(res.vx, 0.32, abs_tol=1e-9)
    assert math.isclose(res.vy, -0.05, abs_tol=1e-9)
    assert math.isclose(res.wz, 0.12, abs_tol=1e-9)

    mod.set_enabled(True)
    res_on = mod.modify(0.32, -0.05, 0.12, [h])
    assert res_on.active is True
    assert res_on.vx < 0.32


def test_idle_robot_not_pushed_by_nearby_human():
    mod = SocialForceModifier(SFMConfig(enable_sfm=True))
    h = HumanInBaseFrame(track_id=1, x=0.9, y=0.0, vx=-0.4, vy=0.0, speed=0.4, is_stationary=False)
    res = mod.modify(0.0, 0.0, 0.0, [h])
    assert res.active is False
    assert (res.vx, res.vy, res.wz) == (0.0, 0.0, 0.0)


def test_head_on_human_slows_and_steers_left():
    mod = SocialForceModifier(SFMConfig(enable_sfm=True, passing_side="left"))
    h = HumanInBaseFrame(track_id=1, x=1.2, y=0.0, vx=-0.6, vy=0.0, speed=0.6, is_stationary=False)
    res = mod.modify(0.35, 0.0, 0.0, [h])
    assert res.active is True
    assert res.vx < 0.35
    assert res.vy > 0.02  # Left lateral push (+y in base_link)
    assert res.wz > 0.02  # CCW yaw alignment toward left pass


def test_overtaking_human_steers_left():
    mod = SocialForceModifier(SFMConfig(enable_sfm=True, passing_side="left"))
    # Overtaken human ahead walking slower in same +x direction (relative vx > 0 closing)
    h = HumanInBaseFrame(track_id=2, x=1.1, y=0.0, vx=0.15, vy=0.0, speed=0.15, is_stationary=False)
    res = mod.modify(0.35, 0.0, 0.0, [h])
    assert res.active is True
    assert res.vy > 0.01
    assert res.wz > 0.01


def test_right_and_none_passing_sides():
    h = HumanInBaseFrame(track_id=1, x=1.2, y=0.0, vx=-0.5, vy=0.0, speed=0.5, is_stationary=False)

    mod_right = SocialForceModifier(SFMConfig(enable_sfm=True, passing_side="right"))
    res_r = mod_right.modify(0.35, 0.0, 0.0, [h])
    assert res_r.active is True
    assert res_r.vy < -0.02
    assert res_r.wz < -0.02

    mod_none = SocialForceModifier(SFMConfig(enable_sfm=True, passing_side="none"))
    res_n = mod_none.modify(0.35, 0.0, 0.0, [h])
    assert res_n.active is True
    assert abs(res_n.vy) < 1e-9
    assert abs(res_n.wz) < 1e-9
    assert res_n.vx < 0.35


def test_anisotropy_front_stronger_than_rear():
    mod = SocialForceModifier(SFMConfig(enable_sfm=True, anisotropy_lambda=0.35, passing_side="none"))
    h_front = HumanInBaseFrame(track_id=1, x=1.2, y=0.0, is_stationary=True)
    h_rear = HumanInBaseFrame(track_id=2, x=-1.2, y=0.0, is_stationary=True)

    res_front = mod.modify(0.30, 0.0, 0.0, [h_front])
    res_rear = mod.modify(0.30, 0.0, 0.0, [h_rear])
    assert abs(res_front.fx) > abs(res_rear.fx)


def test_output_respects_velocity_bounds_even_close_crowd():
    cfg = SFMConfig(enable_sfm=True, max_vx=0.35, max_vx_reverse=0.15, max_vy=0.20, max_wz=0.50)
    mod = SocialForceModifier(cfg)
    crowd = [
        HumanInBaseFrame(track_id=i, x=0.5 + 0.05 * i, y=-0.1, vx=-0.8, vy=0.0, speed=0.8, is_stationary=False)
        for i in range(1, 6)
    ]
    res = mod.modify(0.35, 0.15, 0.45, crowd)
    assert res.active is True
    assert -cfg.max_vx_reverse - 1e-9 <= res.vx <= cfg.max_vx + 1e-9
    assert -cfg.max_vy - 1e-9 <= res.vy <= cfg.max_vy + 1e-9
    assert -cfg.max_wz - 1e-9 <= res.wz <= cfg.max_wz + 1e-9
