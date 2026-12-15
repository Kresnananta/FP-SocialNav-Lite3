#!/usr/bin/env python3
"""ROS 1 safety velocity filter, watchdog, sensor health monitor, and intimate-zone guard."""

import json
import threading
from typing import List, Tuple

import rospy
import tf2_geometry_msgs
import tf2_ros
from geometry_msgs.msg import PointStamped, Twist
from std_msgs.msg import Bool, String

from lite3_social_nav.msg import TrackedPersons
from lite3_social_nav.safety_filter import (
    SafetyFilterConfig,
    SafetyVelocityFilter,
    Twist2D,
    decode_alive_payload,
)


class CmdVelSafetyFilterNode:
    """ROS wrapper around SafetyVelocityFilter."""

    def __init__(self) -> None:
        self.input_topic = rospy.get_param("~input_topic", "/cmd_vel_sfm")
        self.output_topic = rospy.get_param("~output_topic", "/cmd_vel_dryrun")
        self.tracks_topic = rospy.get_param("~tracks_topic", "/social_nav/tracked_persons")
        self.estop_topic = rospy.get_param("~estop_topic", "/social_nav/estop")
        self.status_topic = rospy.get_param("~status_topic", "/social_nav/safety_status")
        self.base_frame = rospy.get_param("~base_frame", "base_link")
        self.publish_rate = float(rospy.get_param("~publish_rate", 20.0))

        required_sensors = rospy.get_param("~required_sensors", ["realsense", "lidar", "odom"])
        cfg = SafetyFilterConfig(
            max_vx=float(rospy.get_param("~max_vx", 0.35)),
            max_vx_reverse=float(rospy.get_param("~max_vx_reverse", 0.20)),
            max_vy=float(rospy.get_param("~max_vy", 0.20)),
            max_wz=float(rospy.get_param("~max_wz", 0.50)),
            max_ax=float(rospy.get_param("~max_ax", 0.50)),
            max_ay=float(rospy.get_param("~max_ay", 0.35)),
            max_awz=float(rospy.get_param("~max_awz", 0.80)),
            stop_decel_multiplier=float(rospy.get_param("~stop_decel_multiplier", 2.0)),
            cmd_timeout=float(rospy.get_param("~cmd_timeout", 0.30)),
            sensor_timeout=float(rospy.get_param("~sensor_timeout", 2.0)),
            require_sensor_health=bool(rospy.get_param("~require_sensor_health", False)),
            required_sensors=tuple(str(s) for s in required_sensors),
            enable_intimate_brake=bool(rospy.get_param("~enable_intimate_brake", True)),
            intimate_brake_radius=float(rospy.get_param("~intimate_brake_radius", 0.55)),
            intimate_all_around_radius=float(rospy.get_param("~intimate_all_around_radius", 0.45)),
            intimate_front_half_angle_deg=float(rospy.get_param("~intimate_front_half_angle_deg", 75.0)),
            tracks_timeout=float(rospy.get_param("~tracks_timeout", 1.0)),
            default_dt=1.0 / max(1.0, self.publish_rate),
        )

        self._lock = threading.RLock()
        self.filter = SafetyVelocityFilter(cfg)

        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(5.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.cmd_pub = rospy.Publisher(self.output_topic, Twist, queue_size=5)
        self.status_pub = rospy.Publisher(self.status_topic, String, queue_size=5)

        self.cmd_sub = rospy.Subscriber(self.input_topic, Twist, self._cmd_cb, queue_size=5)
        self.tracks_sub = rospy.Subscriber(self.tracks_topic, TrackedPersons, self._tracks_cb, queue_size=5)
        self.estop_sub = rospy.Subscriber(self.estop_topic, Bool, self._estop_cb, queue_size=5)

        self.sensor_subs = []
        for sensor_name in cfg.required_sensors:
            topic = f"/sensor_status/{sensor_name}_isalive"
            sub = rospy.Subscriber(
                topic,
                rospy.AnyMsg,
                self._make_sensor_cb(sensor_name),
                queue_size=5,
            )
            self.sensor_subs.append(sub)

        rospy.on_shutdown(self._on_shutdown)
        period = rospy.Duration(1.0 / max(1.0, self.publish_rate))
        self.timer = rospy.Timer(period, self._timer_cb)

        rospy.loginfo(
            "cmd_vel_safety_filter ready (%s -> %s @ %.1f Hz, max=[%.2f, %.2f, %.2f], brake_r=%.2fm)",
            self.input_topic,
            self.output_topic,
            self.publish_rate,
            cfg.max_vx,
            cfg.max_vy,
            cfg.max_wz,
            cfg.intimate_brake_radius,
        )

    def _now_sec(self) -> float:
        return rospy.Time.now().to_sec()

    def _cmd_cb(self, msg: Twist) -> None:
        with self._lock:
            self.filter.update_cmd(
                Twist2D(msg.linear.x, msg.linear.y, msg.angular.z),
                self._now_sec(),
            )

    def _estop_cb(self, msg: Bool) -> None:
        with self._lock:
            self.filter.set_estop(bool(msg.data))

    def _make_sensor_cb(self, sensor_name: str):
        def _cb(msg: rospy.AnyMsg) -> None:
            msg_type = msg._connection_header.get("type", "")
            raw_obj = msg._buff
            raw_bytes = raw_obj.getvalue() if hasattr(raw_obj, "getvalue") else bytes(raw_obj)
            alive = decode_alive_payload(msg_type, raw_bytes)
            if alive is None:
                rospy.logwarn_throttle(
                    5.0,
                    "Unrecognized payload for sensor %s (%s)",
                    sensor_name,
                    msg_type,
                )
                return
            with self._lock:
                self.filter.update_sensor_status(sensor_name, alive, self._now_sec())

        return _cb

    def _tracks_cb(self, msg: TrackedPersons) -> None:
        src_frame = (msg.header.frame_id or "").strip()
        humans_xy: List[Tuple[float, float]] = []

        if not src_frame or src_frame == self.base_frame:
            for t in msg.tracks:
                humans_xy.append((float(t.position.x), float(t.position.y)))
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
                    "cmd_vel_safety_filter TF lookup (%s -> %s) failed: %s",
                    src_frame,
                    self.base_frame,
                    exc,
                )
                return

            for t in msg.tracks:
                pt = PointStamped()
                pt.header.frame_id = src_frame
                pt.point = t.position
                pt_base = tf2_geometry_msgs.do_transform_point(pt, tf_stamped)
                humans_xy.append((float(pt_base.point.x), float(pt_base.point.y)))

        with self._lock:
            self.filter.update_humans_in_base_frame(humans_xy, self._now_sec())

    def _timer_cb(self, _event) -> None:
        with self._lock:
            decision = self.filter.step(self._now_sec())

        out = Twist()
        out.linear.x = decision.twist.vx
        out.linear.y = decision.twist.vy
        out.angular.z = decision.twist.wz
        self.cmd_pub.publish(out)

        status_payload = {
            "state": decision.state,
            "reason": decision.reason,
            "vx": round(decision.twist.vx, 4),
            "vy": round(decision.twist.vy, 4),
            "wz": round(decision.twist.wz, 4),
            "min_human_dist": None
            if decision.min_human_dist is None
            else round(decision.min_human_dist, 3),
            "clamped": decision.clamped,
            "slew_limited": decision.slew_limited,
            "hard_stopped": decision.hard_stopped,
        }
        self.status_pub.publish(String(data=json.dumps(status_payload)))

        if decision.state in ("INTIMATE_BRAKE", "SENSOR_FAULT", "ESTOP", "NON_FINITE_CMD"):
            rospy.logwarn_throttle(
                1.0,
                "Safety hard-stop [%s]: %s (min_human_dist=%s)",
                decision.state,
                decision.reason,
                decision.min_human_dist,
            )

    def _on_shutdown(self) -> None:
        try:
            self.cmd_pub.publish(Twist())
        except rospy.ROSException:
            pass


def main() -> None:
    rospy.init_node("cmd_vel_safety_filter", anonymous=False)
    CmdVelSafetyFilterNode()
    rospy.spin()


if __name__ == "__main__":
    main()
