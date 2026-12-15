#!/usr/bin/env python3
"""Integration verification for AsymmetricSocialLayer inside live move_base costmaps."""

import math
import sys
import threading
import time

import dynamic_reconfigure.client
import rospy
from geometry_msgs.msg import PoseStamped
from map_msgs.msg import OccupancyGridUpdate
from nav_msgs.msg import OccupancyGrid
from nav_msgs.srv import GetPlan

from lite3_social_nav.msg import TrackedPerson, TrackedPersons


class CostmapObserver:
    def __init__(self, topic: str):
        self.topic = topic
        self._lock = threading.Lock()
        self._grid = None
        self._data = None
        self.sub = rospy.Subscriber(topic, OccupancyGrid, self._cb, queue_size=2)
        self.sub_upd = rospy.Subscriber(
            topic + "_updates", OccupancyGridUpdate, self._upd_cb, queue_size=10
        )

    def _cb(self, msg: OccupancyGrid):
        with self._lock:
            self._grid = msg
            self._data = list(msg.data)

    def _upd_cb(self, msg: OccupancyGridUpdate):
        with self._lock:
            if self._grid is None or self._data is None:
                return
            w = self._grid.info.width
            h = self._grid.info.height
            for row in range(msg.height):
                y = msg.y + row
                if y < 0 or y >= h:
                    continue
                src_start = row * msg.width
                dst_start = y * w + msg.x
                for col in range(msg.width):
                    x = msg.x + col
                    if 0 <= x < w:
                        self._data[dst_start + col] = msg.data[src_start + col]

    def wait_for_grid(self, timeout: float = 10.0) -> OccupancyGrid:
        deadline = time.time() + timeout
        while not rospy.is_shutdown() and time.time() < deadline:
            with self._lock:
                if self._grid is not None:
                    return self._grid
            time.sleep(0.05)
        raise RuntimeError(f"Timeout waiting for {self.topic}")

    def snapshot(self):
        with self._lock:
            if self._grid is None or self._data is None:
                raise RuntimeError(f"No grid received yet on {self.topic}")
            return self._grid, list(self._data)

    @staticmethod
    def cost_at_world(grid_tuple, wx: float, wy: float) -> int:
        grid, data = grid_tuple
        res = grid.info.resolution
        ox = grid.info.origin.position.x
        oy = grid.info.origin.position.y
        mx = int(math.floor((wx - ox) / res))
        my = int(math.floor((wy - oy) / res))
        if mx < 0 or my < 0 or mx >= grid.info.width or my >= grid.info.height:
            raise IndexError(f"({wx:.2f}, {wy:.2f}) out of bounds on {grid.header.frame_id}")
        return int(data[my * grid.info.width + mx])


def make_person(track_id: int, x: float, y: float, vx: float, vy: float, stationary: bool) -> TrackedPerson:
    p = TrackedPerson()
    p.track_id = track_id
    p.position.x = x
    p.position.y = y
    p.position.z = 0.0
    p.velocity.x = vx
    p.velocity.y = vy
    p.velocity.z = 0.0
    p.speed = float(math.hypot(vx, vy))
    p.heading = float(math.atan2(vy, vx)) if p.speed > 1e-3 else 0.0
    p.confidence = 0.95
    p.is_stationary = stationary
    return p


def publish_for(pub, tracks, duration_s: float = 1.4, frame_id: str = "odom"):
    rate = rospy.Rate(15)
    deadline = time.time() + duration_s
    while not rospy.is_shutdown() and time.time() < deadline:
        msg = TrackedPersons()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = frame_id
        msg.tracks = tracks
        pub.publish(msg)
        rate.sleep()


def call_make_plan(srv, start_xy, goal_xy):
    req_start = PoseStamped()
    req_start.header.frame_id = "map"
    req_start.header.stamp = rospy.Time.now()
    req_start.pose.position.x = start_xy[0]
    req_start.pose.position.y = start_xy[1]
    req_start.pose.orientation.w = 1.0

    req_goal = PoseStamped()
    req_goal.header.frame_id = "map"
    req_goal.header.stamp = rospy.Time.now()
    req_goal.pose.position.x = goal_xy[0]
    req_goal.pose.position.y = goal_xy[1]
    req_goal.pose.orientation.w = 1.0

    resp = srv(start=req_start, goal=req_goal, tolerance=0.2)
    return resp.plan.poses


def main():
    rospy.init_node("verify_social_costmap", anonymous=False)
    pub = rospy.Publisher("/social_nav/tracked_persons", TrackedPersons, queue_size=5)
    global_obs = CostmapObserver("/move_base/global_costmap/costmap")
    local_obs = CostmapObserver("/move_base/local_costmap/costmap")

    global_obs.wait_for_grid(15.0)
    local_obs.wait_for_grid(15.0)
    rospy.wait_for_service("/move_base/make_plan", timeout=15.0)
    make_plan = rospy.ServiceProxy("/move_base/make_plan", GetPlan)

    dyn_global = dynamic_reconfigure.client.Client(
        "/move_base/global_costmap/social_layer", timeout=10.0
    )
    dyn_local = dynamic_reconfigure.client.Client(
        "/move_base/local_costmap/social_layer", timeout=10.0
    )

    # Robot is placed at (-1.0, -1.5) facing +x in the center of the open lab zone.
    # Start=(-1.0, -1.5), Goal=(2.5, -1.5), Human near (0.8, -1.5).
    rx, ry = -1.0, -1.5
    hx, hy = 0.8, -1.5

    # 1. Head-on human walking -x toward robot
    rospy.loginfo("[1/5] Checking head-on asymmetric cost + GlobalPlanner left bend...")
    head_on_tracks = [make_person(1, hx, hy, -0.8, 0.0, False)]
    publish_for(pub, head_on_tracks, 1.8)

    for label, obs in [("global", global_obs), ("local", local_obs)]:
        grid = obs.snapshot()
        c_center = obs.cost_at_world(grid, hx, hy)
        c_front = obs.cost_at_world(grid, hx - 0.9, hy)
        c_rear = obs.cost_at_world(grid, hx + 0.9, hy)
        c_left = obs.cost_at_world(grid, hx, hy + 0.70)   # robot's LEFT (+y)
        c_right = obs.cost_at_world(grid, hx, hy - 0.70)  # robot's RIGHT (-y)
        rospy.loginfo(
            "  [%s] head-on center=%d front=%d rear=%d left=%d right=%d",
            label, c_center, c_front, c_rear, c_left, c_right,
        )
        assert c_center == 100, f"{label}: intimate center expected 100, got {c_center}"
        assert c_front > c_rear, f"{label}: forward elongation failed ({c_front} <= {c_rear})"
        assert c_right > c_left, f"{label}: left-passing bias failed (right={c_right} <= left={c_left})"

    plan_headon = call_make_plan(make_plan, (rx, ry), (2.5, ry))
    assert len(plan_headon) > 10, "GlobalPlanner failed to return a head-on plan"
    ys_headon = [p.pose.position.y - ry for p in plan_headon]
    rospy.loginfo(
        "  [global_plan head-on] points=%d max_left=%.3fm mean_y=%.3fm",
        len(plan_headon), max(ys_headon), sum(ys_headon) / len(ys_headon),
    )
    assert max(ys_headon) > 0.25 and (sum(ys_headon) / len(ys_headon)) > 0.05, (
        f"Plan did not bend LEFT in head-on scenario (max_left={max(ys_headon):.3f})"
    )

    # 2. Overtaking human walking slowly +x ahead of robot
    rospy.loginfo("[2/5] Checking overtaking left-passing cost + plan bend...")
    overtake_tracks = [make_person(2, hx, hy, 0.3, 0.0, False)]
    publish_for(pub, overtake_tracks, 1.8)

    for label, obs in [("global", global_obs), ("local", local_obs)]:
        grid = obs.snapshot()
        c_left = obs.cost_at_world(grid, hx, hy + 0.70)
        c_right = obs.cost_at_world(grid, hx, hy - 0.70)
        rospy.loginfo("  [%s] overtaking left=%d right=%d", label, c_left, c_right)
        assert c_right > c_left, f"{label}: overtaking left-passing failed (right={c_right} <= left={c_left})"

    plan_overtake = call_make_plan(make_plan, (rx, ry), (2.5, ry))
    assert len(plan_overtake) > 10, "GlobalPlanner failed to return an overtaking plan"
    ys_overtake = [p.pose.position.y - ry for p in plan_overtake]
    rospy.loginfo(
        "  [global_plan overtaking] points=%d max_left=%.3fm mean_y=%.3fm",
        len(plan_overtake), max(ys_overtake), sum(ys_overtake) / len(ys_overtake),
    )
    assert max(ys_overtake) > 0.20 and (sum(ys_overtake) / len(ys_overtake)) > 0.03, (
        f"Plan did not bend LEFT in overtaking scenario (max_left={max(ys_overtake):.3f})"
    )

    # 3. Group interaction space bridge between two stationary humans
    rospy.loginfo("[3/5] Checking group interaction space midpoint cost...")
    group_tracks = [
        make_person(3, hx, hy - 0.60, 0.0, 0.0, True),
        make_person(4, hx, hy + 0.60, 0.0, 0.0, True),
    ]
    publish_for(pub, group_tracks, 1.8)
    for label, obs in [("global", global_obs), ("local", local_obs)]:
        grid = obs.snapshot()
        c_mid = obs.cost_at_world(grid, hx, hy)
        rospy.loginfo("  [%s] group midpoint cost=%d", label, c_mid)
        assert 40 <= c_mid <= 98, f"{label}: expected elevated soft group bridge at midpoint, got {c_mid}"

    # 4. Dynamic reconfigure live switch (passing_side = 1 -> right)
    rospy.loginfo("[4/5] Checking dynamic_reconfigure passing_side=1 flip...")
    dyn_global.update_configuration({"passing_side": 1})
    dyn_local.update_configuration({"passing_side": 1})
    publish_for(pub, head_on_tracks, 1.6)
    for label, obs in [("global", global_obs), ("local", local_obs)]:
        grid = obs.snapshot()
        c_left = obs.cost_at_world(grid, hx, hy + 0.70)
        c_right = obs.cost_at_world(grid, hx, hy - 0.70)
        rospy.loginfo("  [%s] passing_side=right left=%d right=%d", label, c_left, c_right)
        assert c_left > c_right, f"{label}: passing_side=right flip failed (left={c_left} <= right={c_right})"
    # Restore Indonesia left-passing default
    dyn_global.update_configuration({"passing_side": 0})
    dyn_local.update_configuration({"passing_side": 0})

    # 5. Stale track timeout clearing
    rospy.loginfo("[5/5] Checking stale track timeout clearing (> 1.5s)...")
    time.sleep(2.2)
    for label, obs in [("global", global_obs), ("local", local_obs)]:
        grid = obs.snapshot()
        c_center_after = obs.cost_at_world(grid, hx, hy)
        c_side_after = obs.cost_at_world(grid, hx, hy + 0.70)
        rospy.loginfo(
            "  [%s] after timeout center=%d side=%d",
            label, c_center_after, c_side_after,
        )
        assert c_center_after == 0, f"{label}: stale intimate cost not cleared ({c_center_after})"
        assert c_side_after == 0, f"{label}: stale social cost not cleared ({c_side_after})"

    rospy.loginfo("ALL 5 SOCIAL COSTMAP INTEGRATION CHECKS PASSED!")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exc:
        rospy.logerr("verify_social_costmap FAILED: %s", exc)
        sys.exit(1)
