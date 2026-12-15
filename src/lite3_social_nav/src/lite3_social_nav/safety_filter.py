"""Pure Python 3.8 safety velocity filter, watchdog, and intimate-zone guard."""

import math
import struct
from dataclasses import dataclass
from typing import Dict, Iterable, Optional, Tuple


@dataclass
class Twist2D:
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0


@dataclass
class SafetyFilterConfig:
    max_vx: float = 0.35
    max_vx_reverse: float = 0.20
    max_vy: float = 0.20
    max_wz: float = 0.50
    max_ax: float = 0.50
    max_ay: float = 0.35
    max_awz: float = 0.80
    stop_decel_multiplier: float = 2.0
    cmd_timeout: float = 0.30
    sensor_timeout: float = 2.0
    require_sensor_health: bool = False
    required_sensors: Tuple[str, ...] = ("realsense", "lidar", "odom")
    enable_intimate_brake: bool = True
    intimate_brake_radius: float = 0.55
    intimate_all_around_radius: float = 0.45
    intimate_front_half_angle_deg: float = 75.0
    tracks_timeout: float = 1.0
    default_dt: float = 0.05


@dataclass
class SafetyDecision:
    twist: Twist2D
    state: str
    reason: str
    min_human_dist: Optional[float]
    clamped: bool
    slew_limited: bool
    hard_stopped: bool


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def decode_alive_payload(msg_type: str, raw_bytes: bytes) -> Optional[bool]:
    """Decode serialized ROS 1 primitive health payloads from rospy.AnyMsg."""
    if not raw_bytes:
        return None
    normalized = (msg_type or "").strip()
    try:
        if normalized in ("std_msgs/Bool", "std_msgs/Int8", "std_msgs/UInt8"):
            return bool(struct.unpack("<B", raw_bytes[:1])[0])
        if normalized in ("std_msgs/Int16", "std_msgs/UInt16"):
            if len(raw_bytes) < 2:
                return None
            return bool(struct.unpack("<H", raw_bytes[:2])[0])
        if normalized in ("std_msgs/Int32", "std_msgs/UInt32"):
            if len(raw_bytes) < 4:
                return None
            return bool(struct.unpack("<I", raw_bytes[:4])[0])
        if normalized == "std_msgs/String":
            if len(raw_bytes) < 4:
                return None
            (length,) = struct.unpack("<I", raw_bytes[:4])
            if len(raw_bytes) < 4 + length:
                return None
            text = raw_bytes[4 : 4 + length].decode("utf-8", errors="ignore").strip().lower()
            if text in ("true", "1", "ok", "alive"):
                return True
            if text in ("false", "0", "dead", "error"):
                return False
            return None
    except (struct.error, ValueError):
        return None
    return None


class SafetyVelocityFilter:
    """Stateful safety filter enforcing clamping, slew limits, watchdog, sensor health, and intimate brake."""

    def __init__(self, config: Optional[SafetyFilterConfig] = None):
        self.config = config or SafetyFilterConfig()
        self._raw_cmd = Twist2D()
        self._last_cmd_time: Optional[float] = None
        self._last_step_time: Optional[float] = None
        self._last_out = Twist2D()
        self._humans_xy: Tuple[Tuple[float, float], ...] = ()
        self._last_tracks_time: Optional[float] = None
        self._sensor_status: Dict[str, Tuple[bool, float]] = {}
        self._estop: bool = False

    def reset(self) -> None:
        self._raw_cmd = Twist2D()
        self._last_cmd_time = None
        self._last_out = Twist2D()
        self._humans_xy = ()
        self._last_tracks_time = None
        self._sensor_status.clear()

    def update_cmd(self, twist: Twist2D, now: float) -> None:
        if self._last_cmd_time is not None and now + 0.5 < self._last_cmd_time:
            self.reset()
        self._raw_cmd = Twist2D(float(twist.vx), float(twist.vy), float(twist.wz))
        self._last_cmd_time = float(now)

    def update_humans_in_base_frame(self, humans_xy: Iterable[Tuple[float, float]], now: float) -> None:
        if self._last_tracks_time is not None and now + 0.5 < self._last_tracks_time:
            self._humans_xy = ()
        cleaned = []
        for hx, hy in humans_xy:
            if math.isfinite(hx) and math.isfinite(hy):
                cleaned.append((float(hx), float(hy)))
        self._humans_xy = tuple(cleaned)
        self._last_tracks_time = float(now)

    def update_sensor_status(self, sensor_name: str, is_alive: bool, now: float) -> None:
        self._sensor_status[str(sensor_name)] = (bool(is_alive), float(now))

    def set_estop(self, active: bool) -> None:
        self._estop = bool(active)

    def _hard_stop(self, state: str, reason: str, min_human_dist: Optional[float]) -> SafetyDecision:
        self._last_out = Twist2D()
        return SafetyDecision(
            twist=Twist2D(),
            state=state,
            reason=reason,
            min_human_dist=min_human_dist,
            clamped=False,
            slew_limited=False,
            hard_stopped=True,
        )

    def _check_min_human_dist(self, now: float) -> Tuple[Optional[float], bool]:
        if (
            self._last_tracks_time is None
            or now < self._last_tracks_time - 0.5
            or (now - self._last_tracks_time) > self.config.tracks_timeout
            or not self._humans_xy
        ):
            return None, False

        min_dist: Optional[float] = None
        brake_triggered = False
        half_angle_rad = math.radians(self.config.intimate_front_half_angle_deg)
        for hx, hy in self._humans_xy:
            r = math.hypot(hx, hy)
            if min_dist is None or r < min_dist:
                min_dist = r
            bearing = abs(math.atan2(hy, hx))
            if r < self.config.intimate_all_around_radius:
                brake_triggered = True
            elif r < self.config.intimate_brake_radius and bearing <= half_angle_rad:
                brake_triggered = True
        return min_dist, brake_triggered

    def _check_sensors(self, now: float) -> Optional[str]:
        for name, (alive, _ts) in self._sensor_status.items():
            if not alive:
                return f"sensor_unhealthy:{name}"

        if self.config.require_sensor_health:
            for name in self.config.required_sensors:
                if name not in self._sensor_status:
                    return f"sensor_missing:{name}"
                alive, ts = self._sensor_status[name]
                if not alive:
                    return f"sensor_unhealthy:{name}"
                if (now - ts) > self.config.sensor_timeout:
                    return f"sensor_stale:{name}"
        return None

    def step(self, now: float) -> SafetyDecision:
        now = float(now)
        if self._last_step_time is not None and now + 0.5 < self._last_step_time:
            self.reset()
            self._last_step_time = now
            return self._hard_stop("WATCHDOG_TIMEOUT", "clock_jump_reset", None)

        if self._last_step_time is not None and 0.0 < (now - self._last_step_time) <= 1.0:
            dt = now - self._last_step_time
        else:
            dt = self.config.default_dt
        self._last_step_time = now

        min_human_dist, brake_triggered = self._check_min_human_dist(now)

        if self._estop:
            return self._hard_stop("ESTOP", "software_estop_active", min_human_dist)

        sensor_err = self._check_sensors(now)
        if sensor_err is not None:
            return self._hard_stop("SENSOR_FAULT", sensor_err, min_human_dist)

        if self._last_cmd_time is None or (now - self._last_cmd_time) > self.config.cmd_timeout:
            return self._hard_stop("WATCHDOG_TIMEOUT", "cmd_vel_timeout", min_human_dist)

        if not (
            math.isfinite(self._raw_cmd.vx)
            and math.isfinite(self._raw_cmd.vy)
            and math.isfinite(self._raw_cmd.wz)
        ):
            return self._hard_stop("NON_FINITE_CMD", "non_finite_velocity", min_human_dist)

        if self.config.enable_intimate_brake and brake_triggered:
            return self._hard_stop("INTIMATE_BRAKE", "human_in_intimate_zone", min_human_dist)

        cvx = _clamp(self._raw_cmd.vx, -self.config.max_vx_reverse, self.config.max_vx)
        cvy = _clamp(self._raw_cmd.vy, -self.config.max_vy, self.config.max_vy)
        cwz = _clamp(self._raw_cmd.wz, -self.config.max_wz, self.config.max_wz)
        clamped = (
            abs(cvx - self._raw_cmd.vx) > 1e-9
            or abs(cvy - self._raw_cmd.vy) > 1e-9
            or abs(cwz - self._raw_cmd.wz) > 1e-9
        )

        def _slew(prev: float, target: float, max_a: float) -> Tuple[float, bool]:
            eff_a = max_a * self.config.stop_decel_multiplier if abs(target) < 1e-6 else max_a
            max_delta = max(0.0, eff_a * dt)
            nxt = prev + _clamp(target - prev, -max_delta, max_delta)
            return nxt, abs(nxt - target) > 1e-9

        nvx, lim_x = _slew(self._last_out.vx, cvx, self.config.max_ax)
        nvy, lim_y = _slew(self._last_out.vy, cvy, self.config.max_ay)
        nwz, lim_wz = _slew(self._last_out.wz, cwz, self.config.max_awz)
        slew_limited = lim_x or lim_y or lim_wz

        out = Twist2D(nvx, nvy, nwz)
        self._last_out = out
        state = "CLAMPED" if clamped else "OK"
        return SafetyDecision(
            twist=out,
            state=state,
            reason="clamped_to_limits" if clamped else "nominal",
            min_human_dist=min_human_dist,
            clamped=clamped,
            slew_limited=slew_limited,
            hard_stopped=False,
        )
