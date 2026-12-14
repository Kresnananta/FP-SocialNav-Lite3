#!/usr/bin/env python3
"""Module 1 ROS 1 node: YOLO + ByteTrack + 3D Depth + TF2 + Kalman velocity + RViz markers."""

import bisect
import math
import threading
import time
from collections import deque

import cv2
import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import Point
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import ColorRGBA, Header
from visualization_msgs.msg import Marker, MarkerArray

from lite3_social_nav.byte_tracker import ByteTracker
from lite3_social_nav.depth_projector import (
    CameraIntrinsics,
    DepthColorExtrinsics,
    DepthToColorProjector,
    optical_to_base_link_matrix,
    transform_point_matrix,
    transform_point_tf2,
)
from lite3_social_nav.kalman_tracker_3d import KalmanTrackManager3D
from lite3_social_nav.msg import TrackedPerson, TrackedPersons
from lite3_social_nav.yolo_detector import YoloPersonDetector


def _decode_depth_msg(msg):
    """Decode sensor_msgs/Image (16UC1 mm or 32FC1 m) directly into NumPy array."""
    if msg.encoding in ("16UC1", "mono16"):
        return np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width)
    if msg.encoding == "32FC1":
        return np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.width)
    return np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width)


def _decode_color_msg(msg, use_compressed):
    if use_compressed:
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        return cv2.imdecode(buf, cv2.IMREAD_COLOR)
    arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1)
    if msg.encoding == "rgb8":
        return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
    return arr


def _make_circle_points(cx, cy, z, radius, segments=28):
    pts = []
    for i in range(segments + 1):
        ang = 2.0 * math.pi * float(i) / float(segments)
        pts.append(Point(x=cx + radius * math.cos(ang), y=cy + radius * math.sin(ang), z=z))
    return pts


class HumanTrackerNode:
    """Full 3D human detection, tracking, and RViz marker publisher for Lite 3."""

    def __init__(self):
        model_path = rospy.get_param("~model_path", "/ws/models/yolov8n.onnx")
        color_topic = rospy.get_param("~color_topic", "/camera/color/image_raw/compressed")
        depth_topic = rospy.get_param("~depth_topic", "/camera/depth/image_rect_raw")
        color_info_topic = rospy.get_param("~color_info_topic", "/camera/color/camera_info")
        depth_info_topic = rospy.get_param("~depth_info_topic", "/camera/depth/camera_info")
        extrinsics_topic = rospy.get_param("~extrinsics_topic", "/camera/extrinsics/depth_to_color")
        self.use_compressed = bool(rospy.get_param("~use_compressed", True))

        input_size = int(rospy.get_param("~input_size", 640))
        conf_high = float(rospy.get_param("~conf_high", 0.45))
        conf_low = float(rospy.get_param("~conf_low", 0.22))
        new_track_thresh = float(rospy.get_param("~new_track_thresh", 0.50))
        iou_thresh = float(rospy.get_param("~iou_thresh", 0.45))
        match_thresh = float(rospy.get_param("~match_thresh", 0.30))
        second_match_thresh = float(rospy.get_param("~second_match_thresh", 0.35))
        track_buffer = int(rospy.get_param("~track_buffer", 20))
        min_hits_2d = int(rospy.get_param("~min_hits", 2))

        self.target_frame = rospy.get_param("~target_frame", "odom")
        self.base_frame = rospy.get_param("~base_frame", "base_link")
        self.max_sync_slop = float(rospy.get_param("~max_sync_slop", 0.12))
        min_depth = float(rospy.get_param("~min_depth", 0.35))
        max_depth = float(rospy.get_param("~max_depth", 5.0))
        min_roi_points = int(rospy.get_param("~min_roi_points", 15))

        cam_x = float(rospy.get_param("~camera_mount_x", 0.28))
        cam_y = float(rospy.get_param("~camera_mount_y", 0.0))
        cam_z = float(rospy.get_param("~camera_mount_z", 0.10))
        cam_roll = float(rospy.get_param("~camera_mount_roll", 0.0))
        cam_pitch = float(rospy.get_param("~camera_mount_pitch", 0.0))
        cam_yaw = float(rospy.get_param("~camera_mount_yaw", 0.0))
        self.t_opt_to_base = optical_to_base_link_matrix(
            cam_x, cam_y, cam_z, cam_roll, cam_pitch, cam_yaw
        )

        self.intimate_radius = float(rospy.get_param("~intimate_radius", 0.45))
        self.personal_radius = float(rospy.get_param("~personal_radius", 1.20))
        self.publish_debug = bool(rospy.get_param("~publish_debug_image", True))

        tracked_topic = rospy.get_param("~tracked_persons_topic", "/social_nav/tracked_persons")
        markers_topic = rospy.get_param("~markers_topic", "/social_nav/human_markers")
        debug_topic = rospy.get_param("~debug_topic", "/social_nav/detector_debug/compressed")

        self.detector = YoloPersonDetector(
            model_path=model_path,
            input_size=input_size,
            conf_thresh=conf_low,
            iou_thresh=iou_thresh,
        )
        self.byte_tracker = ByteTracker(
            track_high_thresh=conf_high,
            track_low_thresh=conf_low,
            new_track_thresh=new_track_thresh,
            match_thresh=match_thresh,
            second_match_thresh=second_match_thresh,
            track_buffer=track_buffer,
            min_hits=min_hits_2d,
        )
        self.projector = DepthToColorProjector(
            min_depth=min_depth,
            max_depth=max_depth,
            min_roi_points=min_roi_points,
        )
        self.color_intr = CameraIntrinsics.default_lite3_color()
        self.depth_intr = CameraIntrinsics.default_lite3_depth()
        self.extrinsics = DepthColorExtrinsics.default_lite3()
        self.projector.set_camera_models(self.color_intr, self.depth_intr, self.extrinsics)

        self.kalman_mgr = KalmanTrackManager3D(
            min_confirm_hits=int(rospy.get_param("~min_confirm_hits", 3)),
            coast_timeout=float(rospy.get_param("~coast_timeout", 0.8)),
            meas_std=float(rospy.get_param("~kf_meas_std", 0.18)),
            accel_std=float(rospy.get_param("~kf_accel_std", 1.0)),
            max_speed=float(rospy.get_param("~max_human_speed", 2.5)),
            stationary_thresh=float(rospy.get_param("~stationary_speed_thresh", 0.20)),
            max_jump_dist=float(rospy.get_param("~max_jump_dist", 1.2)),
        )

        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(5.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self._lock = threading.Lock()
        self._latest_color = None
        self._depth_ring = deque(maxlen=20)
        self._frame_event = threading.Event()
        self._last_bag_stamp = None
        self._fps_ema = 0.0
        self._frame_count = 0
        self._last_log_t = time.monotonic()

        self.tracks_pub = rospy.Publisher(tracked_topic, TrackedPersons, queue_size=5)
        self.markers_pub = rospy.Publisher(markers_topic, MarkerArray, queue_size=5)
        self.debug_pub = (
            rospy.Publisher(debug_topic, CompressedImage, queue_size=1)
            if self.publish_debug
            else None
        )

        if self.use_compressed:
            self.color_sub = rospy.Subscriber(
                color_topic, CompressedImage, self._color_cb, queue_size=1, buff_size=2**24
            )
        else:
            self.color_sub = rospy.Subscriber(
                color_topic, Image, self._color_cb, queue_size=1, buff_size=2**24
            )
        self.depth_sub = rospy.Subscriber(
            depth_topic, Image, self._depth_cb, queue_size=4, buff_size=2**24
        )
        self.cinfo_sub = rospy.Subscriber(color_info_topic, CameraInfo, self._cinfo_cb, queue_size=1)
        self.dinfo_sub = rospy.Subscriber(depth_info_topic, CameraInfo, self._dinfo_cb, queue_size=1)
        self.extr_sub = None
        try:
            from realsense2_camera.msg import Extrinsics

            self.extr_sub = rospy.Subscriber(extrinsics_topic, Extrinsics, self._extr_cb, queue_size=1)
        except ImportError:
            rospy.logwarn("realsense2_camera/Extrinsics msg unavailable; using calibrated Lite 3 defaults.")

        rospy.loginfo(
            "human_tracker_node ready (backend=%s, provider=%s, target_frame=%s)",
            self.detector.backend,
            self.detector.provider_used,
            self.target_frame,
        )

    def _cinfo_cb(self, msg):
        with self._lock:
            self.color_intr = CameraIntrinsics.from_camera_info(msg)
            self.projector.set_camera_models(self.color_intr, self.depth_intr, self.extrinsics)
        self.cinfo_sub.unregister()

    def _dinfo_cb(self, msg):
        with self._lock:
            self.depth_intr = CameraIntrinsics.from_camera_info(msg)
            self.projector.set_camera_models(self.color_intr, self.depth_intr, self.extrinsics)
        self.dinfo_sub.unregister()

    def _extr_cb(self, msg):
        with self._lock:
            self.extrinsics = DepthColorExtrinsics.from_extrinsics_msg(msg)
            self.projector.set_camera_models(self.color_intr, self.depth_intr, self.extrinsics)
        if self.extr_sub is not None:
            self.extr_sub.unregister()

    def _color_cb(self, msg):
        with self._lock:
            self._latest_color = msg
        self._frame_event.set()

    def _depth_cb(self, msg):
        ts = msg.header.stamp.to_sec()
        if ts <= 0.0:
            ts = rospy.Time.now().to_sec()
        with self._lock:
            if self._depth_ring and ts + 1.0 < self._depth_ring[-1][0]:
                self._depth_ring.clear()
            self._depth_ring.append((ts, msg))

    def _find_nearest_depth(self, target_ts):
        with self._lock:
            if not self._depth_ring:
                return None
            ring = list(self._depth_ring)
        timestamps = [item[0] for item in ring]
        idx = bisect.bisect_left(timestamps, target_ts)
        best = None
        for cand in (idx - 1, idx):
            if 0 <= cand < len(ring):
                if best is None or abs(ring[cand][0] - target_ts) < abs(best[0] - target_ts):
                    best = ring[cand]
        if best is None or abs(best[0] - target_ts) > self.max_sync_slop:
            return None
        return best[1]

    def _transform_to_target(self, xyz_optical, stamp):
        optical_frame = self.color_intr.frame_id or "camera_color_optical_frame"
        p_target = transform_point_tf2(
            self.tf_buffer, xyz_optical, optical_frame, self.target_frame, stamp, timeout_sec=0.05
        )
        if p_target is not None:
            return p_target

        # Fallback: optical -> base_link (static matrix), then base_link -> target_frame via tf2
        p_base = transform_point_matrix(self.t_opt_to_base, xyz_optical)
        if self.target_frame == self.base_frame:
            return p_base
        return transform_point_tf2(
            self.tf_buffer, p_base, self.base_frame, self.target_frame, stamp, timeout_sec=0.05
        )

    def _publish_tracks_and_markers(self, states, stamp):
        header = Header(stamp=stamp, frame_id=self.target_frame)

        msg = TrackedPersons()
        msg.header = header
        for st in states:
            tp = TrackedPerson()
            tp.track_id = st.track_id
            tp.position = Point(x=st.x, y=st.y, z=st.z)
            tp.velocity.x = st.vx
            tp.velocity.y = st.vy
            tp.velocity.z = 0.0
            tp.heading = st.heading
            tp.speed = st.speed
            tp.confidence = st.confidence
            tp.is_stationary = st.is_stationary
            msg.tracks.append(tp)
        self.tracks_pub.publish(msg)

        if self.markers_pub.get_num_connections() == 0:
            return

        ma = MarkerArray()
        clear_marker = Marker()
        clear_marker.header = header
        clear_marker.action = Marker.DELETEALL
        ma.markers.append(clear_marker)

        for st in states:
            # 1. Human cylinder
            cyl = Marker()
            cyl.header = header
            cyl.ns = "human_body"
            cyl.id = st.track_id
            cyl.type = Marker.CYLINDER
            cyl.action = Marker.ADD
            cyl.pose.position.x = st.x
            cyl.pose.position.y = st.y
            cyl.pose.position.z = 0.82
            cyl.pose.orientation.w = 1.0
            cyl.scale.x = 0.44
            cyl.scale.y = 0.44
            cyl.scale.z = 1.64
            cyl.color = ColorRGBA(r=0.1, g=0.85, b=0.45, a=0.75 if st.coasting_sec == 0.0 else 0.45)
            ma.markers.append(cyl)

            # 2. Intimate zone ring (0.45 m)
            int_ring = Marker()
            int_ring.header = header
            int_ring.ns = "intimate_zone"
            int_ring.id = st.track_id
            int_ring.type = Marker.LINE_STRIP
            int_ring.action = Marker.ADD
            int_ring.pose.orientation.w = 1.0
            int_ring.scale.x = 0.03
            int_ring.color = ColorRGBA(r=1.0, g=0.2, b=0.2, a=0.9)
            int_ring.points = _make_circle_points(st.x, st.y, 0.04, self.intimate_radius)
            ma.markers.append(int_ring)

            # 3. Personal zone ring (1.20 m)
            per_ring = Marker()
            per_ring.header = header
            per_ring.ns = "personal_zone"
            per_ring.id = st.track_id
            per_ring.type = Marker.LINE_STRIP
            per_ring.action = Marker.ADD
            per_ring.pose.orientation.w = 1.0
            per_ring.scale.x = 0.025
            per_ring.color = ColorRGBA(r=1.0, g=0.65, b=0.0, a=0.75)
            per_ring.points = _make_circle_points(st.x, st.y, 0.02, self.personal_radius)
            ma.markers.append(per_ring)

            # 4. Velocity arrow (when moving)
            if not st.is_stationary:
                arr = Marker()
                arr.header = header
                arr.ns = "human_velocity"
                arr.id = st.track_id
                arr.type = Marker.ARROW
                arr.action = Marker.ADD
                arr.pose.orientation.w = 1.0
                arr.scale.x = 0.06
                arr.scale.y = 0.12
                arr.scale.z = 0.14
                arr.color = ColorRGBA(r=1.0, g=0.95, b=0.1, a=0.95)
                arrow_len = max(0.35, st.speed)
                arr.points = [
                    Point(x=st.x, y=st.y, z=0.9),
                    Point(
                        x=st.x + arrow_len * math.cos(st.heading),
                        y=st.y + arrow_len * math.sin(st.heading),
                        z=0.9,
                    ),
                ]
                ma.markers.append(arr)

            # 5. Text label
            txt = Marker()
            txt.header = header
            txt.ns = "human_label"
            txt.id = st.track_id
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x = st.x
            txt.pose.position.y = st.y
            txt.pose.position.z = 1.95
            txt.pose.orientation.w = 1.0
            txt.scale.z = 0.24
            txt.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.95)
            vel_txt = "static" if st.is_stationary else f"{st.speed:.2f} m/s"
            txt.text = f"ID {st.track_id} | {vel_txt}"
            ma.markers.append(txt)

        self.markers_pub.publish(ma)

    def _publish_debug_image(self, bgr, tracks_2d, est_map, states_by_id, header):
        if self.debug_pub is None or self.debug_pub.get_num_connections() == 0:
            return
        vis = bgr.copy()
        for tr in tracks_2d:
            x1, y1, x2, y2 = [int(round(v)) for v in tr.tlbr]
            cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 220, 60), 2)
            est = est_map.get(tr.track_id)
            st = states_by_id.get(tr.track_id)
            parts = [f"ID {tr.track_id}"]
            if est is not None:
                parts.append(f"{est.xyz_optical[2]:.2f}m")
            if st is not None:
                parts.append("static" if st.is_stationary else f"{st.speed:.2f}m/s")
            cv2.putText(
                vis,
                " | ".join(parts),
                (x1, max(18, y1 - 6)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.50,
                (0, 255, 90),
                2,
                cv2.LINE_AA,
            )
        cv2.putText(
            vis,
            f"FPS: {self._fps_ema:.1f} | Active 3D: {len(states_by_id)}",
            (10, 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.60,
            (0, 220, 255),
            2,
            cv2.LINE_AA,
        )
        ok, enc = cv2.imencode(".jpg", vis, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        if ok:
            out = CompressedImage()
            out.header = header
            out.format = "jpeg"
            out.data = enc.tobytes()
            self.debug_pub.publish(out)

    def spin(self):
        while not rospy.is_shutdown():
            if not self._frame_event.wait(timeout=0.2):
                continue
            self._frame_event.clear()
            with self._lock:
                cmsg = self._latest_color
                self._latest_color = None
            if cmsg is None:
                continue

            stamp = cmsg.header.stamp if not cmsg.header.stamp.is_zero() else rospy.Time.now()
            ts_sec = stamp.to_sec()
            if self._last_bag_stamp is not None and ts_sec + 1.0 < self._last_bag_stamp:
                # Reset 2D ByteTracker + 3D Kalman on rosbag --loop time reset
                self.byte_tracker = ByteTracker(
                    track_high_thresh=self.byte_tracker.track_high_thresh,
                    track_low_thresh=self.byte_tracker.track_low_thresh,
                    new_track_thresh=self.byte_tracker.new_track_thresh,
                    match_thresh=self.byte_tracker.match_thresh,
                    second_match_thresh=self.byte_tracker.second_match_thresh,
                    track_buffer=self.byte_tracker.track_buffer,
                    min_hits=self.byte_tracker.min_hits,
                )
                self.kalman_mgr.reset()
            self._last_bag_stamp = ts_sec

            dmsg = self._find_nearest_depth(ts_sec)
            if dmsg is None:
                continue

            t0 = time.monotonic()
            bgr = _decode_color_msg(cmsg, self.use_compressed)
            if bgr is None:
                continue
            depth_arr = _decode_depth_msg(dmsg)

            dets = self.detector.detect(bgr)
            tracks_2d = self.byte_tracker.update(dets)

            measurements = []
            est_map = {}
            if tracks_2d:
                with self._lock:
                    cloud = self.projector.project_depth_frame(depth_arr)
                    for tr in tracks_2d:
                        est = self.projector.estimate_box_3d(cloud, tuple(tr.tlbr))
                        if est is None:
                            continue
                        est_map[tr.track_id] = est
                        p_target = self._transform_to_target(est.xyz_optical, stamp)
                        if p_target is not None:
                            measurements.append(
                                (
                                    tr.track_id,
                                    float(p_target[0]),
                                    float(p_target[1]),
                                    float(p_target[2]),
                                    float(tr.score),
                                )
                            )

            states = self.kalman_mgr.update(ts_sec, measurements)
            self._publish_tracks_and_markers(states, stamp)

            states_by_id = {s.track_id: s for s in states}
            self._publish_debug_image(bgr, tracks_2d, est_map, states_by_id, cmsg.header)

            dt = max(1e-4, time.monotonic() - t0)
            inst_fps = 1.0 / dt
            self._fps_ema = inst_fps if self._fps_ema == 0.0 else (0.85 * self._fps_ema + 0.15 * inst_fps)
            self._frame_count += 1

            now = time.monotonic()
            if now - self._last_log_t >= 5.0:
                summary = [(s.track_id, round(s.x, 2), round(s.y, 2), round(s.speed, 2)) for s in states]
                rospy.loginfo(
                    "Tracker3D: %.1f FPS | frames=%d | tracks=%s",
                    self._fps_ema,
                    self._frame_count,
                    summary,
                )
                self._last_log_t = now


def main():
    rospy.init_node("human_tracker_node")
    node = HumanTrackerNode()
    node.spin()


if __name__ == "__main__":
    main()
