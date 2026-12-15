#!/usr/bin/env python3
"""ROS 1 node applying toggleable Social Force Model velocity modification."""

import math
import threading
from typing import List, Optional

import rospy
import tf2_geometry_msgs
import tf2_ros
from geometry_msgs.msg import Point, PointStamped, Twist
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker

from lite3_social_nav.msg import TrackedPersons
from lite3_social_nav.sfm_modifier import HumanInBaseFrame, SFMConfig, SocialForceModifier


class SFMVelocityModifierNode:
    """Subscribes to /cmd_vel_nav and /social_nav/tracked_persons, emits /cmd_vel_sfm."""

    def __init__(self) -> None:
        self.input_topic = rospy.get_param("~input_topic", "/cmd_vel_nav")
        self.output_topic = rospy.get_param("~output_topic", "/cmd_vel_sfm")
        self.tracks_topic = rospy.get_param("~tracks_topic", "/social_nav/tracked_persons")
        self.enable_topic = rospy.get_param("~enable_topic", "/social_nav/enable_sfm")
        self.marker_topic = rospy.get_param("~marker_topic", "/social_nav/sfm_force_marker")
        self.base_frame = rospy.get_param("~base_frame", "base_link")

        cfg = SFMConfig(
            enable_sfm=bool(rospy.get_param("~enable_sfm", True)),
            robot_radius=float(rospy.get_param("~robot_radius", 0.30)),
            human_radius=float(rospy.get_param("~human_radius", 0.25)),
            influence_range=float(rospy.get_param("~influence_range", 2.60)),
            repulsion_A=float(rospy.get_param("~repulsion_A", 0.65)),
            repulsion_B=float(rospy.get_param("~repulsion_B", 0.55)),
            anisotropy_lambda=float(rospy.get_param("~anisotropy_lambda", 0.35)),
            passing_side=str(rospy.get_param("~passing_side", "left")),
            tangential_gain=float(rospy.get_param("~tangential_gain", 0.45)),
            ttc_gain=float(rospy.get_param("~ttc_gain", 0.50)),
            force_to_vel_gain=float(rospy.get_param("~force_to_vel_gain", 0.35)),
            yaw_align_gain=float(rospy.get_param("~yaw_align_gain", 0.65)),
            max_delta_vx=float(rospy.get_param("~max_delta_vx", 0.25)),
            max_delta_vy=float(rospy.get_param("~max_delta_vy", 0.18)),
            max_delta_wz=float(rospy.get_param("~max_delta_wz", 0.30)),
            max_vx=float(rospy.get_param("~max_vx", 0.35)),
            max_vx_reverse=float(rospy.get_param("~max_vx_reverse", 0.15)),
            max_vy=float(rospy.get_param("~max_vy", 0.20)),
            max_wz=float(rospy.get_param("~max_wz", 0.50)),
            min_active_speed=float(rospy.get_param("~min_active_speed", 0.02)),
            min_active_wz=float(rospy.get_param("~min_active_wz", 0.05)),
            allow_reverse_below_dist=float(rospy.get_param("~allow_reverse_below_dist", 0.75)),
            tracks_timeout=float(rospy.get_param("~tracks_timeout", 1.0)),
        )

        self._lock = threading.RLock()
        self.modifier = SocialForceModifier(cfg)
        self._humans: List[HumanInBaseFrame] = []
        self._last_tracks_time: Optional[float] = None

        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(5.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.cmd_pub = rospy.Publisher(self.output_topic, Twist, queue_size=5)
        self.marker_pub = rospy.Publisher(self.marker_topic, Marker, queue_size=2)

        self.cmd_sub = rospy.Subscriber(self.input_topic, Twist, self._cmd_cb, queue_size=5)
        self.tracks_sub = rospy.Subscriber(self.tracks_topic, TrackedPersons, self._tracks_cb, queue_size=5)
        self.enable_sub = rospy.Subscriber(self.enable_topic, Bool, self._enable_cb, queue_size=2)

        rospy.loginfo(
            "sfm_velocity_modifier ready (%s -> %s, enable_sfm=%s, passing_side=%s)",
            self.input_topic,
            self.output_topic,
            cfg.enable_sfm,
            cfg.passing_side,
        )

    def _enable_cb(self, msg: Bool) -> None:
        with self._lock:
            self.modifier.set_enabled(bool(msg.data))
            if not msg.data:
                self._publish_delete_marker()
        rospy.loginfo("SFM enable_sfm switched to %s", bool(msg.data))

    def _tracks_cb(self, msg: TrackedPersons) -> None:
        now = rospy.Time.now().to_sec()
        src_frame = (msg.header.frame_id or "").strip()
        humans: List[HumanInBaseFrame] = []

        if not src_frame or src_frame == self.base_frame:
            for t in msg.tracks:
                humans.append(
                    HumanInBaseFrame(
                        track_id=int(t.track_id),
                        x=float(t.position.x),
                        y=float(t.position.y),
                        vx=float(t.velocity.x),
                        vy=float(t.velocity.y),
                        speed=float(t.speed),
                        is_stationary=bool(t.is_stationary),
                    )
                )
        else:
            try:
                tf_stamped = self.tf_buffer.lookup_transform(
                    self.base_frame, src_frame, rospy.Time(0), rospy.Duration(0.05)
                )
            except (
                tf2_ros.LookupException,
                tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException,
            ) as exc:
                rospy.logwarn_throttle(
                    2.0,
                    "sfm_velocity_modifier TF lookup (%s -> %s) failed: %s",
                    src_frame,
                    self.base_frame,
                    exc,
                )
                return

            q = tf_stamped.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            cy, sy = math.cos(yaw), math.sin(yaw)

            for t in msg.tracks:
                pt = PointStamped()
                pt.header.frame_id = src_frame
                pt.point = t.position
                pt_base = tf2_geometry_msgs.do_transform_point(pt, tf_stamped)
                hvx = float(t.velocity.x) * cy - float(t.velocity.y) * sy
                hvy = float(t.velocity.x) * sy + float(t.velocity.y) * cy
                humans.append(
                    HumanInBaseFrame(
                        track_id=int(t.track_id),
                        x=float(pt_base.point.x),
                        y=float(pt_base.point.y),
                        vx=hvx,
                        vy=hvy,
                        speed=float(t.speed),
                        is_stationary=bool(t.is_stationary),
                    )
                )

        with self._lock:
            if self._last_tracks_time is not None and now + 0.5 < self._last_tracks_time:
                self._humans = []
            self._humans = humans
            self._last_tracks_time = now

    def _publish_force_marker(self, fx: float, fy: float) -> None:
        mag = math.hypot(fx, fy)
        if mag <= 0.05:
            self._publish_delete_marker()
            return

        # Scale force to a crisp 0.20..1.20 m RViz arrow
        vis_scale = min(1.20, max(0.20, 0.70 * mag)) / mag
        m = Marker()
        m.header.stamp = rospy.Time.now()
        m.header.frame_id = self.base_frame
        m.ns = "sfm_force"
        m.id = 0
        m.type = Marker.ARROW
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.points = [
            Point(x=0.0, y=0.0, z=0.25),
            Point(x=fx * vis_scale, y=fy * vis_scale, z=0.25),
        ]
        m.scale.x = 0.05
        m.scale.y = 0.10
        m.scale.z = 0.12
        m.color.r = 0.0
        m.color.g = 0.85
        m.color.b = 1.0
        m.color.a = 0.90
        m.lifetime = rospy.Duration(0.35)
        self.marker_pub.publish(m)

    def _publish_delete_marker(self) -> None:
        m = Marker()
        m.header.stamp = rospy.Time.now()
        m.header.frame_id = self.base_frame
        m.ns = "sfm_force"
        m.id = 0
        m.action = Marker.DELETE
        self.marker_pub.publish(m)

    def _cmd_cb(self, msg: Twist) -> None:
        now = rospy.Time.now().to_sec()
        with self._lock:
            if (
                self._last_tracks_time is None
                or now + 0.5 < self._last_tracks_time
                or (now - self._last_tracks_time) > self.modifier.config.tracks_timeout
            ):
                if self._last_tracks_time is not None and now + 0.5 < self._last_tracks_time:
                    self._humans = []
                    self._last_tracks_time = None
                fresh_humans: List[HumanInBaseFrame] = []
            else:
                fresh_humans = list(self._humans)

            res = self.modifier.modify(
                float(msg.linear.x),
                float(msg.linear.y),
                float(msg.angular.z),
                fresh_humans,
            )

        out = Twist()
        out.linear.x = res.vx
        out.linear.y = res.vy
        out.angular.z = res.wz
        # Event-driven forwarding preserves cmd_vel_safety_filter watchdog protection.
        self.cmd_pub.publish(out)

        if res.active:
            self._publish_force_marker(res.fx, res.fy)
        else:
            self._publish_delete_marker()


def main() -> None:
    rospy.init_node("sfm_velocity_modifier", anonymous=False)
    SFMVelocityModifierNode()
    rospy.spin()


if __name__ == "__main__":
    main()
