"""Pure Python 3.8 Social Force Model (SFM) velocity modifier with Indonesian left-passing bias."""

import math
from dataclasses import dataclass
from typing import Optional, Sequence


@dataclass
class HumanInBaseFrame:
    track_id: int
    x: float
    y: float
    vx: float = 0.0
    vy: float = 0.0
    speed: float = 0.0
    is_stationary: bool = True


@dataclass
class SFMConfig:
    enable_sfm: bool = True
    robot_radius: float = 0.30
    human_radius: float = 0.25
    influence_range: float = 2.60
    repulsion_A: float = 0.65
    repulsion_B: float = 0.55
    anisotropy_lambda: float = 0.35
    passing_side: str = "left"  # "left", "right", "none"
    tangential_gain: float = 0.45
    ttc_gain: float = 0.50
    force_to_vel_gain: float = 0.35
    yaw_align_gain: float = 0.65
    max_delta_vx: float = 0.25
    max_delta_vy: float = 0.18
    max_delta_wz: float = 0.30
    max_vx: float = 0.35
    max_vx_reverse: float = 0.15
    max_vy: float = 0.20
    max_wz: float = 0.50
    min_active_speed: float = 0.02
    min_active_wz: float = 0.05
    allow_reverse_below_dist: float = 0.75
    tracks_timeout: float = 1.0


@dataclass
class SFMResult:
    vx: float
    vy: float
    wz: float
    fx: float
    fy: float
    active: bool
    active_humans: int
    min_dist: Optional[float]


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class SocialForceModifier:
    """Applies directional Helbing-style social repulsion + passing-side tangential steering."""

    def __init__(self, config: Optional[SFMConfig] = None) -> None:
        self.config = config or SFMConfig()

    def set_enabled(self, enabled: bool) -> None:
        self.config.enable_sfm = bool(enabled)

    def modify(
        self,
        vx: float,
        vy: float,
        wz: float,
        humans: Sequence[HumanInBaseFrame],
    ) -> SFMResult:
        if not self.config.enable_sfm:
            return SFMResult(vx=vx, vy=vy, wz=wz, fx=0.0, fy=0.0, active=False, active_humans=0, min_dist=None)

        if not (math.isfinite(vx) and math.isfinite(vy) and math.isfinite(wz)):
            return SFMResult(vx=0.0, vy=0.0, wz=0.0, fx=0.0, fy=0.0, active=False, active_humans=0, min_dist=None)

        speed = math.hypot(vx, vy)
        if speed < self.config.min_active_speed and abs(wz) < self.config.min_active_wz:
            # Stationary robot guard: avoid pushing a stopped robot when humans walk nearby.
            return SFMResult(vx=vx, vy=vy, wz=wz, fx=0.0, fy=0.0, active=False, active_humans=0, min_dist=None)

        if speed >= self.config.min_active_speed:
            ex = vx / speed
            ey = vy / speed
        else:
            ex = 1.0
            ey = 0.0

        r_sum = self.config.robot_radius + self.config.human_radius
        b_safe = max(0.05, self.config.repulsion_B)
        lam = _clamp(self.config.anisotropy_lambda, 0.0, 1.0)
        passing = (self.config.passing_side or "left").strip().lower()
        t_sign = 1.0 if passing == "left" else (-1.0 if passing == "right" else 0.0)

        fx = 0.0
        fy = 0.0
        active_humans = 0
        min_dist: Optional[float] = None

        for h in humans:
            if not (math.isfinite(h.x) and math.isfinite(h.y)):
                continue
            d = math.hypot(h.x, h.y)
            if d <= 0.02 or d > self.config.influence_range:
                continue

            active_humans += 1
            if min_dist is None or d < min_dist:
                min_dist = d

            # Unit vectors: u (robot -> human), n (human -> robot)
            ux = h.x / d
            uy = h.y / d
            nx = -ux
            ny = -uy

            cos_phi = ux * ex + uy * ey
            w_fov = lam + (1.0 - lam) * 0.5 * (1.0 + cos_phi)

            hv_x = h.vx if math.isfinite(h.vx) else 0.0
            hv_y = h.vy if math.isfinite(h.vy) else 0.0
            v_close = (vx - hv_x) * ux + (vy - hv_y) * uy
            ttc_boost = 1.0 + self.config.ttc_gain * min(2.0, v_close / 0.5) if v_close > 0.0 else 1.0

            exponent = min(2.5, (r_sum - d) / b_safe)
            mag_rep = self.config.repulsion_A * math.exp(exponent) * w_fov * ttc_boost

            fx_i = mag_rep * nx
            fy_i = mag_rep * ny

            if cos_phi > 0.1 and t_sign != 0.0:
                # Robot's LEFT normal of the robot->human axis.
                tx_left = -uy
                ty_left = ux
                mag_tan = self.config.tangential_gain * mag_rep * cos_phi * t_sign
                fx_i += mag_tan * tx_left
                fy_i += mag_tan * ty_left

            fx += fx_i
            fy += fy_i

        if active_humans == 0:
            return SFMResult(vx=vx, vy=vy, wz=wz, fx=0.0, fy=0.0, active=False, active_humans=0, min_dist=None)

        dvx = _clamp(self.config.force_to_vel_gain * fx, -self.config.max_delta_vx, self.config.max_delta_vx)
        dvy = _clamp(self.config.force_to_vel_gain * fy, -self.config.max_delta_vy, self.config.max_delta_vy)

        vx_mod = vx + dvx
        if vx > 0.0 and vx_mod < 0.0 and (min_dist is None or min_dist >= self.config.allow_reverse_below_dist):
            vx_mod = 0.0

        vy_mod = vy + dvy
        dwz = _clamp(self.config.yaw_align_gain * dvy, -self.config.max_delta_wz, self.config.max_delta_wz)
        wz_mod = wz + dwz

        out_vx = _clamp(vx_mod, -self.config.max_vx_reverse, self.config.max_vx)
        out_vy = _clamp(vy_mod, -self.config.max_vy, self.config.max_vy)
        out_wz = _clamp(wz_mod, -self.config.max_wz, self.config.max_wz)

        return SFMResult(
            vx=out_vx,
            vy=out_vy,
            wz=out_wz,
            fx=fx,
            fy=fy,
            active=True,
            active_humans=active_humans,
            min_dist=min_dist,
        )
