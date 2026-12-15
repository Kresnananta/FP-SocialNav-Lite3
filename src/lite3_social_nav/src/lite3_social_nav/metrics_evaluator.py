"""Pure Python 3.8 + NumPy social navigation trial metrics evaluator, exporter, and plotter."""

import bisect
import csv
import math
import os
from collections import defaultdict
from dataclasses import asdict, dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np


@dataclass
class PoseSample:
    t: float
    x: float
    y: float
    yaw: float = 0.0


@dataclass
class CmdSample:
    t: float
    vx: float
    vy: float
    wz: float


@dataclass
class HumanSnapshot:
    t: float
    frame_id: str
    persons: Tuple[Tuple[int, float, float, float, float], ...]  # (track_id, x, y, vx, vy)


@dataclass
class GoalEvent:
    t: float
    x: float
    y: float


@dataclass
class TrialData:
    bag_name: str
    scenario: str
    mode: str
    poses: Sequence[PoseSample]
    cmds: Sequence[CmdSample]
    humans: Sequence[HumanSnapshot]
    goals: Sequence[GoalEvent]
    move_base_result_statuses: Sequence[Tuple[float, int]]
    safety_states: Sequence[Tuple[float, str]]
    duration_s: float


@dataclass
class TrialMetrics:
    bag_name: str
    scenario: str
    mode: str
    duration_s: float
    goal_reached: bool
    time_to_goal_s: Optional[float]
    path_length_m: float
    straight_line_dist_m: float
    path_efficiency_ratio: Optional[float]
    d_min_m: Optional[float]
    intimate_intrusion_pct: Optional[float]
    personal_intrusion_pct: Optional[float]
    human_samples: int
    passing_side_observed: str
    mean_speed_mps: float
    max_speed_mps: float
    linear_jerk_rms: float
    angular_jerk_rms: float
    freeze_duration_s: float
    freeze_flag: bool
    collision_flag: bool
    intimate_brake_count: int


CSV_COLUMNS = [
    "bag_name",
    "scenario",
    "mode",
    "duration_s",
    "goal_reached",
    "time_to_goal_s",
    "path_length_m",
    "straight_line_dist_m",
    "path_efficiency_ratio",
    "d_min_m",
    "intimate_intrusion_pct",
    "personal_intrusion_pct",
    "human_samples",
    "passing_side_observed",
    "mean_speed_mps",
    "max_speed_mps",
    "linear_jerk_rms",
    "angular_jerk_rms",
    "freeze_duration_s",
    "freeze_flag",
    "collision_flag",
    "intimate_brake_count",
]


def infer_scenario_and_mode(bag_path: str) -> Tuple[str, str]:
    """Infer scenario and control mode labels from bag filename."""
    name = os.path.basename(bag_path).lower()

    scenario = "unknown"
    for token, label in (
        ("crossing_group", "crossing_group"),
        ("head_on", "head_on"),
        ("headon", "head_on"),
        ("overtaking", "overtaking"),
        ("overtake", "overtaking"),
        ("crossing", "crossing"),
        ("group", "group"),
        ("static", "static"),
    ):
        if token in name:
            scenario = label
            break

    mode = "unknown"
    for token, label in (
        ("mode_a", "mode_a"),
        ("mode_b", "mode_b"),
        ("mode_c", "mode_c"),
        ("social_no_sfm", "social_no_sfm"),
        ("social_sfm", "social_sfm"),
        ("baseline", "baseline"),
    ):
        if token in name:
            mode = label
            break

    return scenario, mode


def _nearest_pose(poses: Sequence[PoseSample], pose_times: Sequence[float], t: float, max_dt: float) -> Optional[PoseSample]:
    if not poses:
        return None
    idx = bisect.bisect_left(pose_times, t)
    candidates: List[PoseSample] = []
    if idx < len(poses):
        candidates.append(poses[idx])
    if idx > 0:
        candidates.append(poses[idx - 1])
    best = min(candidates, key=lambda p: abs(p.t - t))
    if abs(best.t - t) > max_dt:
        return None
    return best


def _compute_path_length(poses: Sequence[PoseSample]) -> float:
    total = 0.0
    if len(poses) < 2:
        return total
    anchor = poses[0]
    for p in poses[1:]:
        step = math.hypot(p.x - anchor.x, p.y - anchor.y)
        if step >= 0.002:
            total += step
            anchor = p
    return total


def _compute_jerk_and_speeds(
    cmds: Sequence[CmdSample], poses: Sequence[PoseSample]
) -> Tuple[float, float, float, float]:
    mean_speed = 0.0
    max_speed = 0.0
    lin_jerk_rms = 0.0
    ang_jerk_rms = 0.0

    sorted_cmds = sorted(cmds, key=lambda c: c.t)
    if sorted_cmds:
        speeds = [math.hypot(c.vx, c.vy) for c in sorted_cmds]
        mean_speed = float(np.mean(speeds))
        max_speed = float(np.max(speeds))

        filtered = [sorted_cmds[0]]
        for c in sorted_cmds[1:]:
            if c.t - filtered[-1].t >= 0.02:
                filtered.append(c)

        if len(filtered) >= 3:
            times = np.array([c.t for c in filtered], dtype=np.float64)
            v_arr = np.array([math.hypot(c.vx, c.vy) for c in filtered], dtype=np.float64)
            w_arr = np.array([c.wz for c in filtered], dtype=np.float64)

            dt1 = np.diff(times)
            valid1 = dt1 >= 0.02
            if np.sum(valid1) >= 2:
                acc_v = np.diff(v_arr) / dt1
                acc_w = np.diff(w_arr) / dt1
                t_mid = 0.5 * (times[:-1] + times[1:])
                dt2 = np.diff(t_mid)
                valid2 = dt2 >= 0.02
                if np.any(valid2):
                    jv = np.diff(acc_v)[valid2] / dt2[valid2]
                    jw = np.diff(acc_w)[valid2] / dt2[valid2]
                    lin_jerk_rms = float(np.sqrt(np.mean(jv ** 2)))
                    ang_jerk_rms = float(np.sqrt(np.mean(jw ** 2)))
    elif len(poses) >= 2:
        pose_speeds: List[float] = []
        for a, b in zip(poses[:-1], poses[1:]):
            dt = b.t - a.t
            if dt >= 0.02:
                pose_speeds.append(math.hypot(b.x - a.x, b.y - a.y) / dt)
        if pose_speeds:
            mean_speed = float(np.mean(pose_speeds))
            max_speed = float(np.max(pose_speeds))

    return mean_speed, max_speed, lin_jerk_rms, ang_jerk_rms


def _compute_human_distances(
    poses: Sequence[PoseSample],
    pose_times: Sequence[float],
    humans: Sequence[HumanSnapshot],
) -> List[Tuple[float, float, PoseSample, Tuple[int, float, float, float, float]]]:
    """Return list of (t, min_dist_m, robot_pose, closest_person) per valid snapshot."""
    results: List[Tuple[float, float, PoseSample, Tuple[int, float, float, float, float]]] = []
    for snap in humans:
        if not snap.persons:
            continue
        rpose = _nearest_pose(poses, pose_times, snap.t, max_dt=0.25)
        if rpose is None:
            continue
        frame_lower = (snap.frame_id or "").strip().lower()
        is_base = frame_lower in ("base_link", "base_footprint")
        best_d: Optional[float] = None
        best_p = None
        for p in snap.persons:
            _, px, py, _, _ = p
            if not (math.isfinite(px) and math.isfinite(py)):
                continue
            if is_base:
                d = math.hypot(px, py)
                hx_world = rpose.x + px * math.cos(rpose.yaw) - py * math.sin(rpose.yaw)
                hy_world = rpose.y + px * math.sin(rpose.yaw) + py * math.cos(rpose.yaw)
                p_world = (p[0], hx_world, hy_world, p[3], p[4])
            else:
                d = math.hypot(rpose.x - px, rpose.y - py)
                p_world = p
            if best_d is None or d < best_d:
                best_d = d
                best_p = p_world
        if best_d is not None and best_p is not None:
            results.append((snap.t, best_d, rpose, best_p))
    return results


def compute_trial_metrics(
    trial: TrialData,
    intimate_r: float = 0.45,
    personal_r: float = 1.20,
    collision_r: float = 0.35,
    goal_tol_m: float = 0.35,
    freeze_speed_thresh: float = 0.03,
    freeze_streak_s: float = 4.0,
) -> TrialMetrics:
    """Compute quantitative social navigation metrics from a recorded trial."""
    poses = sorted(trial.poses, key=lambda p: p.t)
    pose_times = [p.t for p in poses]
    cmds = sorted(trial.cmds, key=lambda c: c.t)
    goals = sorted(trial.goals, key=lambda g: g.t)
    statuses = sorted(trial.move_base_result_statuses, key=lambda s: s[0])

    path_length = _compute_path_length(poses)
    mean_speed, max_speed, lin_jerk, ang_jerk = _compute_jerk_and_speeds(cmds, poses)

    # Determine trial start timestamp
    if goals:
        t_start = goals[0].t
    else:
        t_start = poses[0].t if poses else 0.0
        for c in cmds:
            if math.hypot(c.vx, c.vy) >= 0.02 or abs(c.wz) >= 0.05:
                t_start = c.t
                break

    # Goal reached & time-to-goal
    goal_reached = False
    time_to_goal: Optional[float] = None
    t_goal: Optional[float] = None

    for st_t, code in statuses:
        if code == 3 and st_t >= t_start:
            goal_reached = True
            t_goal = st_t
            time_to_goal = max(0.0, st_t - t_start)
            break

    if not goal_reached and goals and poses:
        last_goal = goals[-1]
        for p in poses:
            if p.t >= t_start and math.hypot(p.x - last_goal.x, p.y - last_goal.y) <= goal_tol_m:
                goal_reached = True
                t_goal = p.t
                time_to_goal = max(0.0, p.t - t_start)
                break

    # Straight-line distance & path efficiency ratio
    start_pose = _nearest_pose(poses, pose_times, t_start, max_dt=5.0) if poses else None
    if start_pose is None and poses:
        start_pose = poses[0]

    straight_line = 0.0
    end_x, end_y = (0.0, 0.0)
    if start_pose is not None:
        if goals:
            end_x, end_y = goals[-1].x, goals[-1].y
            straight_line = math.hypot(end_x - start_pose.x, end_y - start_pose.y)
        elif poses:
            end_x, end_y = poses[-1].x, poses[-1].y
            straight_line = math.hypot(end_x - start_pose.x, end_y - start_pose.y)

    path_eff: Optional[float] = None
    if straight_line >= 0.20:
        path_eff = path_length / straight_line

    # Human distance, intrusion %, passing side
    dist_samples = _compute_human_distances(poses, pose_times, trial.humans)
    human_samples = len(dist_samples)
    d_min: Optional[float] = None
    intimate_pct: Optional[float] = None
    personal_pct: Optional[float] = None
    passing_side = "none"

    if human_samples > 0:
        d_vals = [item[1] for item in dist_samples]
        d_min = float(min(d_vals))
        intimate_hits = sum(1 for d in d_vals if d < intimate_r)
        personal_hits = sum(1 for d in d_vals if d < personal_r)
        intimate_pct = 100.0 * float(intimate_hits) / float(human_samples)
        personal_pct = 100.0 * float(personal_hits) / float(human_samples)

        if start_pose is not None and straight_line >= 0.50:
            closest_item = min(dist_samples, key=lambda item: item[1])
            _, _, rpose, hperson = closest_item
            ux = (end_x - start_pose.x) / straight_line
            uy = (end_y - start_pose.y) / straight_line
            # Robot offset relative to human projected onto travel LEFT normal (-uy, ux)
            lat = (rpose.x - hperson[1]) * (-uy) + (rpose.y - hperson[2]) * ux
            if lat > 0.15:
                passing_side = "left"
            elif lat < -0.15:
                passing_side = "right"

    # Freeze detection within active navigation window [t_start, t_end]
    freeze_duration = 0.0
    max_streak = 0.0
    if len(poses) >= 2 and goals:
        last_goal = goals[-1]
        t_end = t_goal if t_goal is not None else poses[-1].t
        active_poses = [p for p in poses if t_start <= p.t <= t_end]
        cur_streak = 0.0
        for a, b in zip(active_poses[:-1], active_poses[1:]):
            dt = b.t - a.t
            if dt <= 0.0 or dt > 1.0:
                cur_streak = 0.0
                continue
            spd = math.hypot(b.x - a.x, b.y - a.y) / dt
            dist_goal = math.hypot(b.x - last_goal.x, b.y - last_goal.y)
            if spd < freeze_speed_thresh and dist_goal > 0.40:
                freeze_duration += dt
                cur_streak += dt
                if cur_streak > max_streak:
                    max_streak = cur_streak
            else:
                cur_streak = 0.0
    freeze_flag = max_streak >= freeze_streak_s

    # Safety brake transitions & collision flag
    intimate_brake_count = 0
    prev_state = ""
    for _, st in sorted(trial.safety_states, key=lambda s: s[0]):
        if st == "INTIMATE_BRAKE" and prev_state != "INTIMATE_BRAKE":
            intimate_brake_count += 1
        prev_state = st
    collision_flag = bool(d_min is not None and d_min < collision_r)

    return TrialMetrics(
        bag_name=trial.bag_name,
        scenario=trial.scenario,
        mode=trial.mode,
        duration_s=trial.duration_s,
        goal_reached=goal_reached,
        time_to_goal_s=time_to_goal,
        path_length_m=path_length,
        straight_line_dist_m=straight_line,
        path_efficiency_ratio=path_eff,
        d_min_m=d_min,
        intimate_intrusion_pct=intimate_pct,
        personal_intrusion_pct=personal_pct,
        human_samples=human_samples,
        passing_side_observed=passing_side,
        mean_speed_mps=mean_speed,
        max_speed_mps=max_speed,
        linear_jerk_rms=lin_jerk,
        angular_jerk_rms=ang_jerk,
        freeze_duration_s=freeze_duration,
        freeze_flag=freeze_flag,
        collision_flag=collision_flag,
        intimate_brake_count=intimate_brake_count,
    )


def _fmt_opt(val: Optional[float], decimals: int = 3) -> str:
    if val is None:
        return "N/A"
    return f"{val:.{decimals}f}"


def write_csv_report(metrics_list: Sequence[TrialMetrics], csv_path: str) -> None:
    """Write per-trial metrics to CSV."""
    parent = os.path.dirname(os.path.abspath(csv_path))
    if parent:
        os.makedirs(parent, exist_ok=True)
    with open(csv_path, "w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=CSV_COLUMNS)
        writer.writeheader()
        for m in metrics_list:
            row = asdict(m)
            for k, v in row.items():
                if isinstance(v, float):
                    row[k] = round(v, 4)
            writer.writerow(row)


def _mean_std_str(values: Sequence[Optional[float]], decimals: int = 2) -> str:
    valid = [float(v) for v in values if v is not None]
    if not valid:
        return "N/A"
    mean_v = float(np.mean(valid))
    if len(valid) == 1:
        return f"{mean_v:.{decimals}f}"
    std_v = float(np.std(valid, ddof=1))
    return f"{mean_v:.{decimals}f} ± {std_v:.{decimals}f}"


def format_markdown_report(metrics_list: Sequence[TrialMetrics]) -> str:
    """Render Per-Trial and Grouped Scenario×Mode Markdown summary tables."""
    lines: List[str] = []
    lines.append("# Social Navigation Metrics Evaluation")
    lines.append("")
    lines.append("## 1. Per-Trial Metrics")
    lines.append("")
    lines.append(
        "| Bag | Scenario | Mode | Reached | Time (s) | Path (m) | Ratio | "
        "d_min (m) | Intimate % | Personal % | Passing | Jerk_v | Freeze | Collision |"
    )
    lines.append(
        "| :--- | :--- | :--- | :---: | ---: | ---: | ---: | "
        "---: | ---: | ---: | :---: | ---: | :---: | :---: |"
    )

    for m in metrics_list:
        lines.append(
            f"| {m.bag_name} | {m.scenario} | {m.mode} | "
            f"{'YES' if m.goal_reached else 'NO'} | "
            f"{_fmt_opt(m.time_to_goal_s, 2)} | "
            f"{m.path_length_m:.2f} | "
            f"{_fmt_opt(m.path_efficiency_ratio, 2)} | "
            f"{_fmt_opt(m.d_min_m, 2)} | "
            f"{_fmt_opt(m.intimate_intrusion_pct, 1)} | "
            f"{_fmt_opt(m.personal_intrusion_pct, 1)} | "
            f"{m.passing_side_observed} | "
            f"{m.linear_jerk_rms:.2f} | "
            f"{'YES' if m.freeze_flag else 'NO'} | "
            f"{'YES' if m.collision_flag else 'NO'} |"
        )

    lines.append("")
    lines.append("## 2. Grouped Summary (Scenario × Mode)")
    lines.append("")
    lines.append(
        "| Scenario | Mode | Trials | Success Rate | Time-to-Goal (s) | Path Ratio | "
        "d_min (m) | Intimate Intrusion (%) | Personal Intrusion (%) | Linear Jerk RMS | Freeze Rate | Collision Rate |"
    )
    lines.append(
        "| :--- | :--- | ---: | ---: | ---: | ---: | "
        "---: | ---: | ---: | ---: | ---: | ---: |"
    )

    grouped: Dict[Tuple[str, str], List[TrialMetrics]] = defaultdict(list)
    for m in metrics_list:
        grouped[(m.scenario, m.mode)].append(m)

    for (scenario, mode) in sorted(grouped.keys()):
        items = grouped[(scenario, mode)]
        n = len(items)
        succ_pct = 100.0 * sum(1 for x in items if x.goal_reached) / n
        freeze_pct = 100.0 * sum(1 for x in items if x.freeze_flag) / n
        coll_pct = 100.0 * sum(1 for x in items if x.collision_flag) / n
        lines.append(
            f"| {scenario} | {mode} | {n} | {succ_pct:.0f}% | "
            f"{_mean_std_str([x.time_to_goal_s for x in items], 2)} | "
            f"{_mean_std_str([x.path_efficiency_ratio for x in items], 2)} | "
            f"{_mean_std_str([x.d_min_m for x in items], 2)} | "
            f"{_mean_std_str([x.intimate_intrusion_pct for x in items], 1)} | "
            f"{_mean_std_str([x.personal_intrusion_pct for x in items], 1)} | "
            f"{_mean_std_str([x.linear_jerk_rms for x in items], 2)} | "
            f"{freeze_pct:.0f}% | {coll_pct:.0f}% |"
        )

    lines.append("")
    return "\n".join(lines)


def save_trajectory_plot(trial: TrialData, metrics: TrialMetrics, out_png: str) -> bool:
    """Save 2-panel PNG plot: (1) XY trajectory + proxemic rings, (2) min human distance over time."""
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.patches import Circle
    except ImportError:
        return False

    parent = os.path.dirname(os.path.abspath(out_png))
    if parent:
        os.makedirs(parent, exist_ok=True)

    poses = sorted(trial.poses, key=lambda p: p.t)
    pose_times = [p.t for p in poses]
    dist_samples = _compute_human_distances(poses, pose_times, trial.humans)

    fig, (ax_xy, ax_d) = plt.subplots(1, 2, figsize=(11.5, 4.8))

    # Left panel: XY trajectory + humans + proxemic rings + goals
    if poses:
        xs = [p.x for p in poses]
        ys = [p.y for p in poses]
        ax_xy.plot(xs, ys, color="#1f77b4", linewidth=2.0, label="Robot path")
        ax_xy.scatter([xs[0]], [ys[0]], color="green", s=60, zorder=5, label="Start")
        ax_xy.scatter([xs[-1]], [ys[-1]], color="navy", marker="s", s=55, zorder=5, label="End")

    if trial.goals:
        g = trial.goals[-1]
        ax_xy.scatter([g.x], [g.y], color="gold", edgecolor="black", marker="*", s=160, zorder=6, label="Goal")

    if dist_samples:
        hxs = [item[3][1] for item in dist_samples]
        hys = [item[3][2] for item in dist_samples]
        ax_xy.scatter(hxs, hys, color="#d62728", s=16, alpha=0.6, label="Human track")
        closest = min(dist_samples, key=lambda item: item[1])
        chx, chy = closest[3][1], closest[3][2]
        ax_xy.add_patch(Circle((chx, chy), 0.45, fill=False, edgecolor="red", linestyle="-", linewidth=1.4, label="Intimate 0.45m"))
        ax_xy.add_patch(Circle((chx, chy), 1.20, fill=False, edgecolor="orange", linestyle="--", linewidth=1.2, label="Personal 1.20m"))

    ax_xy.set_title(f"{trial.scenario} | {trial.mode} (passing: {metrics.passing_side_observed})")
    ax_xy.set_xlabel("X (m)")
    ax_xy.set_ylabel("Y (m)")
    ax_xy.set_aspect("equal", adjustable="datalim")
    ax_xy.grid(True, linestyle=":", alpha=0.5)
    ax_xy.legend(loc="best", fontsize=8)

    # Right panel: minimum human distance over time
    if dist_samples:
        t0 = poses[0].t if poses else dist_samples[0][0]
        ts = [item[0] - t0 for item in dist_samples]
        ds = [item[1] for item in dist_samples]
        ax_d.plot(ts, ds, color="#2ca02c", linewidth=1.8, label="d_min(t)")
    else:
        ax_d.text(0.5, 0.5, "No human distance samples", ha="center", va="center", transform=ax_d.transAxes)

    ax_d.axhline(0.45, color="red", linestyle="--", linewidth=1.2, label="Intimate (0.45 m)")
    ax_d.axhline(1.20, color="orange", linestyle="--", linewidth=1.2, label="Personal (1.20 m)")
    dmin_txt = _fmt_opt(metrics.d_min_m, 2)
    ax_d.set_title(f"Robot-Human Distance (d_min={dmin_txt} m)")
    ax_d.set_xlabel("Elapsed Time (s)")
    ax_d.set_ylabel("Distance (m)")
    ax_d.grid(True, linestyle=":", alpha=0.5)
    ax_d.legend(loc="best", fontsize=8)

    fig.tight_layout()
    fig.savefig(out_png, dpi=140)
    plt.close(fig)
    return True
