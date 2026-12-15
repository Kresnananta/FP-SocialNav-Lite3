#!/usr/bin/env python3
"""Automated ROS 1 rosbag evaluator for Lite 3 social navigation trials."""

import argparse
import glob
import json
import math
import os
import sys
from typing import Dict, List, Optional

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
PKG_SRC = os.path.join(REPO_ROOT, "src", "lite3_social_nav", "src")
if PKG_SRC not in sys.path:
    sys.path.insert(0, PKG_SRC)

import rosbag  # noqa: E402

from lite3_social_nav.metrics_evaluator import (  # noqa: E402
    CmdSample,
    GoalEvent,
    HumanSnapshot,
    PoseSample,
    TrialData,
    TrialMetrics,
    compute_trial_metrics,
    format_markdown_report,
    infer_scenario_and_mode,
    save_trajectory_plot,
    write_csv_report,
)


def _quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _stamp_sec(msg, bag_t) -> float:
    hdr = getattr(msg, "header", None)
    if hdr is not None and hasattr(hdr, "stamp") and not hdr.stamp.is_zero():
        return float(hdr.stamp.to_sec())
    return float(bag_t.to_sec())


def load_trial_from_bag(bag_path: str, cmd_topic_override: Optional[str] = None) -> TrialData:
    poses_by_topic: Dict[str, List[PoseSample]] = {
        "/social_nav/odom": [],
        "/leg_odom": [],
        "/leg_odom2": [],
    }
    cmds_by_topic: Dict[str, List[CmdSample]] = {}
    if cmd_topic_override:
        cmds_by_topic[cmd_topic_override] = []
    else:
        for topic in ("/cmd_vel", "/cmd_vel_dryrun", "/cmd_vel_sfm", "/cmd_vel_nav"):
            cmds_by_topic[topic] = []

    humans: List[HumanSnapshot] = []
    goals: List[GoalEvent] = []
    statuses: List[tuple] = []
    safety_states: List[tuple] = []

    topics_to_read = (
        list(poses_by_topic.keys())
        + list(cmds_by_topic.keys())
        + [
            "/social_nav/tracked_persons",
            "/move_base_simple/goal",
            "/move_base/goal",
            "/move_base/result",
            "/social_nav/safety_status",
        ]
    )

    first_t: Optional[float] = None
    last_t: Optional[float] = None

    with rosbag.Bag(bag_path, "r") as bag:
        for topic, msg, bag_t in bag.read_messages(topics=topics_to_read):
            t_bag = float(bag_t.to_sec())
            if first_t is None or t_bag < first_t:
                first_t = t_bag
            if last_t is None or t_bag > last_t:
                last_t = t_bag

            if topic in ("/social_nav/odom", "/leg_odom2"):
                t_sec = _stamp_sec(msg, bag_t)
                pose = msg.pose.pose
                poses_by_topic[topic].append(
                    PoseSample(t=t_sec, x=float(pose.position.x), y=float(pose.position.y), yaw=_quat_to_yaw(pose.orientation))
                )
            elif topic == "/leg_odom":
                t_sec = _stamp_sec(msg, bag_t)
                pose = msg.pose.pose
                poses_by_topic[topic].append(
                    PoseSample(t=t_sec, x=float(pose.position.x), y=float(pose.position.y), yaw=_quat_to_yaw(pose.orientation))
                )
            elif topic in cmds_by_topic:
                cmds_by_topic[topic].append(
                    CmdSample(
                        t=t_bag,
                        vx=float(msg.linear.x),
                        vy=float(msg.linear.y),
                        wz=float(msg.angular.z),
                    )
                )
            elif topic == "/social_nav/tracked_persons":
                t_sec = _stamp_sec(msg, bag_t)
                frame_id = str(getattr(msg.header, "frame_id", ""))
                persons = tuple(
                    (
                        int(tr.track_id),
                        float(tr.position.x),
                        float(tr.position.y),
                        float(tr.velocity.x),
                        float(tr.velocity.y),
                    )
                    for tr in msg.tracks
                )
                humans.append(HumanSnapshot(t=t_sec, frame_id=frame_id, persons=persons))
            elif topic == "/move_base_simple/goal":
                goals.append(
                    GoalEvent(t=t_bag, x=float(msg.pose.position.x), y=float(msg.pose.position.y))
                )
            elif topic == "/move_base/goal":
                tp = msg.goal.target_pose
                goals.append(
                    GoalEvent(t=t_bag, x=float(tp.pose.position.x), y=float(tp.pose.position.y))
                )
            elif topic == "/move_base/result":
                statuses.append((t_bag, int(msg.status.status)))
            elif topic == "/social_nav/safety_status":
                try:
                    payload = json.loads(msg.data)
                    st = str(payload.get("state", ""))
                    if st:
                        safety_states.append((t_bag, st))
                except (ValueError, TypeError):
                    pass

    poses: List[PoseSample] = []
    for ptopic in ("/social_nav/odom", "/leg_odom", "/leg_odom2"):
        if poses_by_topic[ptopic]:
            poses = poses_by_topic[ptopic]
            break

    cmds: List[CmdSample] = []
    if cmd_topic_override:
        cmds = cmds_by_topic[cmd_topic_override]
    else:
        for ctopic in ("/cmd_vel", "/cmd_vel_dryrun", "/cmd_vel_sfm", "/cmd_vel_nav"):
            if cmds_by_topic[ctopic]:
                cmds = cmds_by_topic[ctopic]
                break

    duration_s = max(0.0, (last_t - first_t)) if (first_t is not None and last_t is not None) else 0.0
    scenario, mode = infer_scenario_and_mode(bag_path)
    return TrialData(
        bag_name=os.path.basename(bag_path),
        scenario=scenario,
        mode=mode,
        poses=poses,
        cmds=cmds,
        humans=humans,
        goals=goals,
        move_base_result_statuses=statuses,
        safety_states=safety_states,
        duration_s=duration_s,
    )


def _expand_inputs(inputs: List[str]) -> List[str]:
    bags: List[str] = []
    for item in inputs:
        if os.path.isdir(item):
            bags.extend(sorted(glob.glob(os.path.join(item, "*.bag"))))
        elif os.path.isfile(item):
            bags.append(item)
        else:
            matches = sorted(glob.glob(item))
            bags.extend([m for m in matches if m.endswith(".bag") and os.path.isfile(m)])
    # Deduplicate while preserving order
    seen = set()
    unique: List[str] = []
    for b in bags:
        ab = os.path.abspath(b)
        if ab not in seen:
            seen.add(ab)
            unique.append(b)
    return unique


def main() -> int:
    parser = argparse.ArgumentParser(description="Evaluate social navigation trial rosbags.")
    parser.add_argument("inputs", nargs="+", help="One or more .bag files or directories containing .bag files")
    parser.add_argument("--csv", default=None, help="Output CSV path")
    parser.add_argument("--md", default=None, help="Output Markdown report path")
    parser.add_argument("--plot-dir", default=None, help="Directory to save per-trial trajectory PNG plots")
    parser.add_argument("--cmd-topic", default=None, help="Override cmd_vel topic name")
    parser.add_argument("--intimate-radius", type=float, default=0.45, help="Intimate zone radius in meters (default 0.45)")
    parser.add_argument("--personal-radius", type=float, default=1.20, help="Personal zone radius in meters (default 1.20)")
    args = parser.parse_args()

    bag_files = _expand_inputs(args.inputs)
    if not bag_files:
        print("Error: no .bag files found for provided inputs.", file=sys.stderr)
        return 1

    metrics_list: List[TrialMetrics] = []
    for bag_path in bag_files:
        trial = load_trial_from_bag(bag_path, cmd_topic_override=args.cmd_topic)
        metrics = compute_trial_metrics(
            trial,
            intimate_r=args.intimate_radius,
            personal_r=args.personal_radius,
        )
        metrics_list.append(metrics)

        if args.plot_dir:
            stem = os.path.splitext(os.path.basename(bag_path))[0]
            out_png = os.path.join(args.plot_dir, f"{stem}.png")
            save_trajectory_plot(trial, metrics, out_png)

    md_text = format_markdown_report(metrics_list)
    print(md_text)

    if args.csv:
        write_csv_report(metrics_list, args.csv)
    if args.md:
        parent = os.path.dirname(os.path.abspath(args.md))
        if parent:
            os.makedirs(parent, exist_ok=True)
        with open(args.md, "w", encoding="utf-8") as fh:
            fh.write(md_text)

    return 0


if __name__ == "__main__":
    sys.exit(main())
