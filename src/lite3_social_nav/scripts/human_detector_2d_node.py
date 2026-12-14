#!/usr/bin/env python3
"""ROS 1 node for 2D YOLO person detection + ByteTrack tracking with compressed debug view."""

import threading
import time

import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import CompressedImage, Image

from lite3_social_nav.byte_tracker import ByteTracker
from lite3_social_nav.yolo_detector import YoloPersonDetector


class HumanDetector2DNode:
    """Runs YOLO person detection + ByteTrack on RealSense color stream."""

    def __init__(self):
        model_path = rospy.get_param("~model_path", "/ws/models/yolov8n.onnx")
        color_topic = rospy.get_param("~color_topic", "/camera/color/image_raw/compressed")
        self.use_compressed = rospy.get_param("~use_compressed", True)
        input_size = int(rospy.get_param("~input_size", 640))
        conf_high = float(rospy.get_param("~conf_high", 0.45))
        conf_low = float(rospy.get_param("~conf_low", 0.15))
        new_track_thresh = float(rospy.get_param("~new_track_thresh", 0.50))
        iou_thresh = float(rospy.get_param("~iou_thresh", 0.45))
        match_thresh = float(rospy.get_param("~match_thresh", 0.30))
        second_match_thresh = float(rospy.get_param("~second_match_thresh", 0.35))
        track_buffer = int(rospy.get_param("~track_buffer", 20))
        min_hits = int(rospy.get_param("~min_hits", 2))
        self.publish_debug = rospy.get_param("~publish_debug_image", True)
        debug_topic = rospy.get_param("~debug_topic", "/social_nav/detector_debug/compressed")

        self.detector = YoloPersonDetector(
            model_path=model_path,
            input_size=input_size,
            conf_thresh=conf_low,
            iou_thresh=iou_thresh,
        )
        self.tracker = ByteTracker(
            track_high_thresh=conf_high,
            track_low_thresh=conf_low,
            new_track_thresh=new_track_thresh,
            match_thresh=match_thresh,
            second_match_thresh=second_match_thresh,
            track_buffer=track_buffer,
            min_hits=min_hits,
        )

        self.bridge = CvBridge()
        self._lock = threading.Lock()
        self._latest_msg = None
        self._frame_event = threading.Event()
        self._fps_ema = 0.0
        self._frame_count = 0
        self._last_log_t = time.monotonic()

        self.debug_pub = (
            rospy.Publisher(debug_topic, CompressedImage, queue_size=1)
            if self.publish_debug
            else None
        )

        if self.use_compressed:
            self.sub = rospy.Subscriber(
                color_topic,
                CompressedImage,
                self._msg_cb,
                queue_size=1,
                buff_size=2**24,
            )
        else:
            self.sub = rospy.Subscriber(
                color_topic,
                Image,
                self._msg_cb,
                queue_size=1,
                buff_size=2**24,
            )

        rospy.loginfo(
            "human_detector_2d_node ready (backend=%s, provider=%s, topic=%s)",
            self.detector.backend,
            self.detector.provider_used,
            color_topic,
        )

    def _msg_cb(self, msg):
        with self._lock:
            self._latest_msg = msg
        self._frame_event.set()

    def _decode_bgr(self, msg):
        if self.use_compressed:
            buf = np.frombuffer(msg.data, dtype=np.uint8)
            return cv2.imdecode(buf, cv2.IMREAD_COLOR)
        return self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

    def _publish_debug_frame(self, bgr_img, tracks, header):
        if self.debug_pub is None or self.debug_pub.get_num_connections() == 0:
            return
        vis = bgr_img.copy()
        for t in tracks:
            x1, y1, x2, y2 = [int(round(v)) for v in t.tlbr]
            cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 220, 60), 2)
            label = f"ID {t.track_id} ({t.score:.2f})"
            cv2.putText(
                vis,
                label,
                (x1, max(18, y1 - 6)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (0, 255, 80),
                2,
                cv2.LINE_AA,
            )
        cv2.putText(
            vis,
            f"FPS: {self._fps_ema:.1f} | Tracks: {len(tracks)}",
            (10, 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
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
                msg = self._latest_msg
                self._latest_msg = None
            if msg is None:
                continue

            t0 = time.monotonic()
            bgr = self._decode_bgr(msg)
            if bgr is None:
                continue
            dets = self.detector.detect(bgr)
            tracks = self.tracker.update(dets)
            dt = max(1e-4, time.monotonic() - t0)
            inst_fps = 1.0 / dt
            self._fps_ema = inst_fps if self._fps_ema == 0.0 else (0.85 * self._fps_ema + 0.15 * inst_fps)
            self._frame_count += 1

            self._publish_debug_frame(bgr, tracks, msg.header)

            now = time.monotonic()
            if now - self._last_log_t >= 5.0:
                ids = [t.track_id for t in tracks]
                rospy.loginfo(
                    "Detector2D: %.1f FPS | frames=%d | active_ids=%s",
                    self._fps_ema,
                    self._frame_count,
                    ids,
                )
                self._last_log_t = now


def main():
    rospy.init_node("human_detector_2d_node")
    node = HumanDetector2DNode()
    node.spin()


if __name__ == "__main__":
    main()
