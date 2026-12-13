#!/usr/bin/env python3
"""Broadcasts odom -> base_link TF from /leg_odom and republishes clean nav_msgs/Odometry."""

import math
import threading

import rospy
import tf2_ros
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry


def quat_to_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class LegOdomTFBroadcaster:
    """Converts Lite 3 /leg_odom PoseWithCovarianceStamped into TF + nav_msgs/Odometry."""

    def __init__(self):
        self.odom_frame = rospy.get_param("~odom_frame", "odom")
        self.base_frame = rospy.get_param("~base_frame", "base_link")
        self.flatten_2d = rospy.get_param("~flatten_2d", True)
        self.publish_tf = rospy.get_param("~publish_tf", True)
        self.output_odom_topic = rospy.get_param("~output_odom_topic", "/social_nav/odom")
        self.leg_odom_topic = rospy.get_param("~leg_odom_topic", "/leg_odom")
        self.leg_odom2_topic = rospy.get_param("~leg_odom2_topic", "/leg_odom2")

        self.tf_broadcaster = tf2_ros.TransformBroadcaster()
        self.odom_pub = rospy.Publisher(self.output_odom_topic, Odometry, queue_size=20)

        self._lock = threading.Lock()
        self._last_stamp = None
        self._prev_x = None
        self._prev_y = None
        self._prev_yaw = None
        self._latest_twist = None
        self._latest_twist_rx = None

        self.odom_sub = rospy.Subscriber(
            self.leg_odom_topic, PoseWithCovarianceStamped, self._leg_odom_cb, queue_size=50
        )
        self.odom2_sub = rospy.Subscriber(
            self.leg_odom2_topic, Odometry, self._leg_odom2_cb, queue_size=20
        )

        rospy.loginfo(
            "leg_odom_tf_broadcaster started (%s -> %s, flatten_2d=%s, out=%s)",
            self.odom_frame,
            self.base_frame,
            self.flatten_2d,
            self.output_odom_topic,
        )

    def _leg_odom2_cb(self, msg):
        tw = msg.twist.twist
        if (
            abs(tw.linear.x) > 1e-6
            or abs(tw.linear.y) > 1e-6
            or abs(tw.angular.z) > 1e-6
        ):
            with self._lock:
                self._latest_twist = tw
                self._latest_twist_rx = rospy.Time.now()

    def _leg_odom_cb(self, msg):
        stamp = msg.header.stamp
        if stamp.is_zero():
            stamp = rospy.Time.now()

        with self._lock:
            if self._last_stamp is not None:
                if stamp + rospy.Duration(1.0) < self._last_stamp:
                    # Handle rosbag --loop time jump backward cleanly
                    self._last_stamp = None
                    self._prev_x = None
                    self._prev_y = None
                    self._prev_yaw = None
                    self._latest_twist_rx = None
                elif stamp <= self._last_stamp:
                    return

            pose = msg.pose.pose
            x = pose.position.x
            y = pose.position.y
            yaw = quat_to_yaw(pose.orientation)

            if self.flatten_2d:
                z = 0.0
                qx = 0.0
                qy = 0.0
                qz = math.sin(0.5 * yaw)
                qw = math.cos(0.5 * yaw)
            else:
                z = pose.position.z
                qx = pose.orientation.x
                qy = pose.orientation.y
                qz = pose.orientation.z
                qw = pose.orientation.w

            vx = 0.0
            vy = 0.0
            wz = 0.0

            # Use finite difference on planar pose unless a fresh non-zero /leg_odom2 twist exists
            use_odom2_twist = (
                self._latest_twist is not None
                and self._latest_twist_rx is not None
                and (rospy.Time.now() - self._latest_twist_rx).to_sec() < 0.25
            )
            if use_odom2_twist:
                vx = self._latest_twist.linear.x
                vy = self._latest_twist.linear.y
                wz = self._latest_twist.angular.z
            elif self._last_stamp is not None and self._prev_x is not None:
                dt = (stamp - self._last_stamp).to_sec()
                if 1e-3 <= dt <= 1.0:
                    dx = x - self._prev_x
                    dy = y - self._prev_y
                    dyaw = normalize_angle(yaw - self._prev_yaw)
                    cos_y = math.cos(yaw)
                    sin_y = math.sin(yaw)
                    # Rotate world displacement into base_link frame
                    vx_raw = (cos_y * dx + sin_y * dy) / dt
                    vy_raw = (-sin_y * dx + cos_y * dy) / dt
                    wz_raw = dyaw / dt
                    vx = max(-3.0, min(3.0, vx_raw))
                    vy = max(-3.0, min(3.0, vy_raw))
                    wz = max(-5.0, min(5.0, wz_raw))

            self._last_stamp = stamp
            self._prev_x = x
            self._prev_y = y
            self._prev_yaw = yaw

        if self.publish_tf:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp
            tf_msg.header.frame_id = self.odom_frame
            tf_msg.child_frame_id = self.base_frame
            tf_msg.transform.translation.x = x
            tf_msg.transform.translation.y = y
            tf_msg.transform.translation.z = z
            tf_msg.transform.rotation.x = qx
            tf_msg.transform.rotation.y = qy
            tf_msg.transform.rotation.z = qz
            tf_msg.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf_msg)

        odom_msg = Odometry()
        odom_msg.header.stamp = stamp
        odom_msg.header.frame_id = self.odom_frame
        odom_msg.child_frame_id = self.base_frame
        odom_msg.pose.pose.position.x = x
        odom_msg.pose.pose.position.y = y
        odom_msg.pose.pose.position.z = z
        odom_msg.pose.pose.orientation.x = qx
        odom_msg.pose.pose.orientation.y = qy
        odom_msg.pose.pose.orientation.z = qz
        odom_msg.pose.pose.orientation.w = qw
        odom_msg.pose.covariance = list(msg.pose.covariance)
        odom_msg.twist.twist.linear.x = vx
        odom_msg.twist.twist.linear.y = vy
        odom_msg.twist.twist.angular.z = wz
        self.odom_pub.publish(odom_msg)


def main():
    rospy.init_node("leg_odom_tf_broadcaster")
    LegOdomTFBroadcaster()
    rospy.spin()


if __name__ == "__main__":
    main()
