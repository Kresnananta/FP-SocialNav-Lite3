"""Unit tests for social navigation rosbag metrics evaluator core."""

import csv
import math
import os

from lite3_social_nav.metrics_evaluator import (
    CmdSample,
    GoalEvent,
    HumanSnapshot,
    PoseSample,
    TrialData,
    compute_trial_metrics,
    format_markdown_report,
    infer_scenario_and_mode,
    save_trajectory_plot,
    write_csv_report,
)


def _make_curved_left_trial() -> TrialData:
    poses = []
    cmds = []
    humans = []
    dt = 0.1
    # Travel from (0, 0) to (4.0, 0) over 14s curving left (+y up to 0.90m) around human at (2.0, 0.0)
    for k in range(141):
        t = 100.0 + k * dt
        u = k / 140.0
        x = 4.0 * u
        y = 0.90 * math.sin(math.pi * u)
        yaw = math.atan2(0.90 * math.pi * math.cos(math.pi * u), 4.0)
        poses.append(PoseSample(t=t, x=x, y=y, yaw=yaw))
        cmds.append(CmdSample(t=t, vx=0.30, vy=0.05 * math.cos(math.pi * u), wz=0.10))
        humans.append(HumanSnapshot(t=t, frame_id="odom", persons=((1, 2.0, 0.0, -0.5, 0.0),)))

    return TrialData(
        bag_name="trial_head_on_mode_c_01.bag",
        scenario="head_on",
        mode="mode_c",
        poses=poses,
        cmds=cmds,
        humans=humans,
        goals=[GoalEvent(t=100.0, x=4.0, y=0.0)],
        move_base_result_statuses=[(114.0, 3)],
        safety_states=[(100.0, "OK"), (107.0, "OK"), (114.0, "OK")],
        duration_s=14.0,
    )


def test_nominal_left_passing_trial_metrics():
    trial = _make_curved_left_trial()
    m = compute_trial_metrics(trial)
    assert m.goal_reached is True
    assert math.isclose(m.time_to_goal_s, 14.0, abs_tol=1e-6)
    assert math.isclose(m.straight_line_dist_m, 4.0, abs_tol=1e-3)
    assert m.path_length_m > 4.2
    assert 1.05 < m.path_efficiency_ratio < 1.30
    assert math.isclose(m.d_min_m, 0.90, abs_tol=0.02)
    assert math.isclose(m.intimate_intrusion_pct, 0.0, abs_tol=1e-6)
    assert m.personal_intrusion_pct > 0.0
    assert m.passing_side_observed == "left"
    assert m.freeze_flag is False
    assert m.collision_flag is False


def test_intimate_intrusion_and_collision_detection():
    poses = [PoseSample(t=10.0 + i * 0.2, x=0.5 * i, y=0.0) for i in range(9)]
    humans = [HumanSnapshot(t=10.0 + i * 0.2, frame_id="odom", persons=((1, 2.0, 0.0, 0.0, 0.0),)) for i in range(9)]
    # Closest sample at i=4 -> robot at (2.0, 0.0), d_min = 0.0 < 0.35m collision & < 0.45m intimate
    trial = TrialData(
        bag_name="trial_head_on_mode_a_01.bag",
        scenario="head_on",
        mode="mode_a",
        poses=poses,
        cmds=[CmdSample(t=10.0 + i * 0.2, vx=0.3, vy=0.0, wz=0.0) for i in range(9)],
        humans=humans,
        goals=[GoalEvent(t=10.0, x=4.0, y=0.0)],
        move_base_result_statuses=[(11.6, 3)],
        safety_states=[(10.8, "INTIMATE_BRAKE"), (11.0, "INTIMATE_BRAKE"), (11.2, "OK")],
        duration_s=1.6,
    )
    m = compute_trial_metrics(trial)
    assert math.isclose(m.d_min_m, 0.0, abs_tol=1e-6)
    assert m.intimate_intrusion_pct > 0.0
    assert m.collision_flag is True
    assert m.intimate_brake_count == 1


def test_jerk_smoothness_and_freeze_detection():
    poses = []
    cmds = []
    for k in range(60):
        t = 10.0 + k * 0.1
        # Stationary freeze at x=0.5 for 5.0 seconds while goal is at x=4.0
        x = 0.5 if k < 50 else 0.5 + 0.3 * (k - 50) * 0.1
        poses.append(PoseSample(t=t, x=x, y=0.0))
        vx = 0.35 if (k % 2 == 0) else 0.05  # oscillating jerky commands
        cmds.append(CmdSample(t=t, vx=vx, vy=0.0, wz=0.2 if k % 2 == 0 else -0.2))

    trial = TrialData(
        bag_name="trial_crossing_mode_a_02.bag",
        scenario="crossing",
        mode="mode_a",
        poses=poses,
        cmds=cmds,
        humans=[],
        goals=[GoalEvent(t=10.0, x=4.0, y=0.0)],
        move_base_result_statuses=[],
        safety_states=[],
        duration_s=6.0,
    )
    m = compute_trial_metrics(trial)
    assert m.goal_reached is False
    assert m.freeze_flag is True
    assert m.freeze_duration_s >= 4.5
    assert m.linear_jerk_rms > 5.0
    assert m.angular_jerk_rms > 5.0
    assert m.d_min_m is None


def test_scenario_and_mode_inference():
    assert infer_scenario_and_mode("/tmp/trial_head_on_mode_c_01.bag") == ("head_on", "mode_c")
    assert infer_scenario_and_mode("bags/trial_overtaking_mode_b_03.bag") == ("overtaking", "mode_b")
    assert infer_scenario_and_mode("trial_crossing_group_mode_a_02.bag") == ("crossing_group", "mode_a")
    assert infer_scenario_and_mode("02_head_on.bag") == ("head_on", "unknown")


def test_csv_and_markdown_export(tmp_path):
    m1 = compute_trial_metrics(_make_curved_left_trial())
    csv_file = tmp_path / "metrics.csv"
    write_csv_report([m1], str(csv_file))

    with open(csv_file, "r", encoding="utf-8") as fh:
        rows = list(csv.DictReader(fh))
    assert len(rows) == 1
    assert rows[0]["scenario"] == "head_on"
    assert rows[0]["mode"] == "mode_c"

    md = format_markdown_report([m1])
    assert "Per-Trial Metrics" in md
    assert "Grouped Summary" in md
    assert "head_on" in md and "mode_c" in md


def test_trajectory_plot_generation(tmp_path):
    trial = _make_curved_left_trial()
    m = compute_trial_metrics(trial)
    out_png = tmp_path / "traj.png"
    ok = save_trajectory_plot(trial, m, str(out_png))
    assert ok is True
    assert os.path.isfile(out_png)
    assert os.path.getsize(out_png) > 1000
