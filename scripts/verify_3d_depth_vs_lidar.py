#!/usr/bin/env python3
"""Validates RGB-D 3D person distance against RoboSense /scan LiDAR clusters in a rosbag."""

import argparse
import bisect
import math

import cv2
import numpy as np
import rosbag

from lite3_social_nav.byte_tracker import ByteTracker
from lite3_social_nav.depth_projector import (
    CameraIntrinsics,
    DepthColorExtrinsics,
    DepthToColorProjector,
    optical_to_base_link_matrix,
    transform_point_matrix,
)
from lite3_social_nav.yolo_detector import YoloPersonDetector


def scan_to_base_link_xy(scan_msg, lidar_x=0.16, lidar_y=0.0, lidar_yaw=1.57):
    ranges = np.asarray(scan_msg.ranges, dtype=np.float64)
    angles = scan_msg.angle_min + np.arange(len(ranges), dtype=np.float64) * scan_msg.angle_increment
    valid = np.isfinite(ranges) & (ranges >= max(0.25, scan_msg.range_min)) & (ranges <= 8.0)
    r = ranges[valid]
    a = angles[valid]
    xl = r * np.cos(a)
    yl = r * np.sin(a)
    c, s = math.cos(lidar_yaw), math.sin(lidar_yaw)
    xb = c * xl - s * yl + lidar_x
    yb = s * xl + c * yl + lidar_y
    return xb, yb


def main():
    parser = argparse.ArgumentParser(description="Verify RGB-D 3D person depth vs /scan LiDAR")
    parser.add_argument("bag_file", help="Path to recorded rosbag")
    parser.add_argument("--model", default="/ws/models/yolov8n.onnx")
    parser.add_argument("--stride", type=int, default=2, help="Process every Nth synced frame")
    parser.add_argument("--lidar-yaw", type=float, default=1.57, help="Factory base_link->rslidar yaw")
    parser.add_argument("--camera-x", type=float, default=0.28)
    parser.add_argument("--camera-z", type=float, default=0.10)
    args = parser.parse_args()

    bag = rosbag.Bag(args.bag_file, "r")

    color_intr = CameraIntrinsics.default_lite3_color()
    depth_intr = CameraIntrinsics.default_lite3_depth()
    extr = DepthColorExtrinsics.default_lite3()

    depths = []
    scans = []
    colors = []

    for topic, msg, t in bag.read_messages(
        topics=[
            "/camera/color/camera_info",
            "/camera/depth/camera_info",
            "/camera/extrinsics/depth_to_color",
            "/camera/color/image_raw/compressed",
            "/camera/depth/image_rect_raw",
            "/scan",
        ]
    ):
        ts = t.to_sec()
        if topic == "/camera/color/camera_info":
            color_intr = CameraIntrinsics.from_camera_info(msg)
        elif topic == "/camera/depth/camera_info":
            depth_intr = CameraIntrinsics.from_camera_info(msg)
        elif topic == "/camera/extrinsics/depth_to_color":
            extr = DepthColorExtrinsics.from_extrinsics_msg(msg)
        elif topic == "/camera/color/image_raw/compressed":
            colors.append((msg.header.stamp.to_sec() or ts, msg))
        elif topic == "/camera/depth/image_rect_raw":
            depths.append((msg.header.stamp.to_sec() or ts, msg))
        elif topic == "/scan":
            scans.append((msg.header.stamp.to_sec() or ts, msg))
    bag.close()

    depth_ts = [d[0] for d in depths]
    scan_ts = [s[0] for s in scans]

    projector = DepthToColorProjector(min_depth=0.35, max_depth=6.0, min_roi_points=15)
    projector.set_camera_models(color_intr, depth_intr, extr)

    det = YoloPersonDetector(args.model, input_size=640, conf_thresh=0.22, iou_thresh=0.45)
    tracker = ByteTracker(track_high_thresh=0.45, track_low_thresh=0.22, new_track_thresh=0.50, min_hits=2)
    t_opt_to_base = optical_to_base_link_matrix(camera_x=args.camera_x, camera_y=0.0, camera_z=args.camera_z)

    abs_errors = []
    signed_errors = []
    timeline = []
    t0 = colors[0][0] if colors else 0.0

    for idx, (ct, cmsg) in enumerate(colors):
        if idx % args.stride != 0:
            continue
        di = bisect.bisect_left(depth_ts, ct)
        best_d = None
        for cand in (di - 1, di):
            if 0 <= cand < len(depths):
                if best_d is None or abs(depths[cand][0] - ct) < abs(depths[best_d][0] - ct):
                    best_d = cand
        if best_d is None or abs(depths[best_d][0] - ct) > 0.08:
            continue

        si = bisect.bisect_left(scan_ts, ct)
        best_s = None
        for cand in (si - 1, si):
            if 0 <= cand < len(scans):
                if best_s is None or abs(scans[cand][0] - ct) < abs(scans[best_s][0] - ct):
                    best_s = cand
        if best_s is None or abs(scans[best_s][0] - ct) > 0.20:
            continue

        bgr = cv2.imdecode(np.frombuffer(cmsg.data, dtype=np.uint8), cv2.IMREAD_COLOR)
        dmsg = depths[best_d][1]
        depth_arr = np.frombuffer(dmsg.data, dtype=np.uint16).reshape(dmsg.height, dmsg.width)

        dets = det.detect(bgr)
        tracks = tracker.update(dets)
        if not tracks:
            continue

        cloud = projector.project_depth_frame(depth_arr)
        xb, yb = scan_to_base_link_xy(scans[best_s][1], lidar_yaw=args.lidar_yaw)
        r_scan = np.hypot(xb, yb)
        phi_scan = np.arctan2(yb, xb)

        for tr in tracks:
            est = projector.estimate_box_3d(cloud, tuple(tr.tlbr))
            if est is None:
                continue
            p_base = transform_point_matrix(t_opt_to_base, est.xyz_optical)
            r_cam = float(np.hypot(p_base[0], p_base[1]))
            phi_cam = float(math.atan2(p_base[1], p_base[0]))

            dphi = np.abs(np.arctan2(np.sin(phi_scan - phi_cam), np.cos(phi_scan - phi_cam)))
            sector = (dphi <= math.radians(12.0)) & (r_scan >= max(0.4, r_cam - 0.6)) & (r_scan <= r_cam + 0.6)
            if np.count_nonzero(sector) < 2:
                continue
            r_lidar = float(np.percentile(r_scan[sector], 25))
            err = r_cam - r_lidar
            abs_errors.append(abs(err))
            signed_errors.append(err)
            timeline.append((ct - t0, tr.track_id, r_cam, r_lidar, p_base[0], p_base[1]))

    print(f"=== RGB-D vs LiDAR Verification: {args.bag_file} ===")
    print(f"Matched 3D person-LiDAR samples: {len(abs_errors)}")
    if not abs_errors:
        print("No matched samples found!")
        return

    print(
        f"Abs Error (all)  -> mean: {np.mean(abs_errors):.3f} m | "
        f"median: {np.median(abs_errors):.3f} m | "
        f"p90: {np.percentile(abs_errors, 90):.3f} m | "
        f"signed bias (cam-lidar): {np.mean(signed_errors):+.3f} m"
    )
    in_range = [abs(rc - rl) for _, _, rc, rl, _, _ in timeline if 1.0 <= rl <= 4.0]
    in_range_signed = [(rc - rl) for _, _, rc, rl, _, _ in timeline if 1.0 <= rl <= 4.0]
    if in_range:
        print(
            f"Abs Error (1-4m) -> n={len(in_range)} | mean: {np.mean(in_range):.3f} m | "
            f"median: {np.median(in_range):.3f} m | "
            f"signed bias: {np.mean(in_range_signed):+.3f} m"
        )
    # Print ~3s bucket summary to inspect distance progression
    buckets = {}
    for dt_s, tid, rc, rl, px, py in timeline:
        b = int(dt_s // 3.0)
        buckets.setdefault(b, []).append((rc, rl))
    for b in sorted(buckets):
        rcs = [v[0] for v in buckets[b]]
        rls = [v[1] for v in buckets[b]]
        print(
            f"  t=[{b*3:2d}-{(b+1)*3:2d}s] n={len(rcs):2d} | "
            f"cam_med={np.median(rcs):.2f}m vs lidar_med={np.median(rls):.2f}m "
            f"(diff={np.median(rcs)-np.median(rls):+.2f}m)"
        )


if __name__ == "__main__":
    main()
