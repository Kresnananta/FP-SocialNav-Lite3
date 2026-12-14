"""Vectorized RealSense depth-to-color projection and 3D person localization."""

import math
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np


@dataclass
class CameraIntrinsics:
    """Pinhole camera intrinsic model."""

    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    frame_id: str = ""

    @classmethod
    def from_camera_info(cls, msg) -> "CameraIntrinsics":
        return cls(
            width=int(msg.width),
            height=int(msg.height),
            fx=float(msg.K[0]),
            fy=float(msg.K[4]),
            cx=float(msg.K[2]),
            cy=float(msg.K[5]),
            frame_id=str(msg.header.frame_id),
        )

    @classmethod
    def default_lite3_color(cls) -> "CameraIntrinsics":
        return cls(
            width=848,
            height=480,
            fx=604.01904296875,
            fy=603.3391723632812,
            cx=433.1359558105469,
            cy=251.73941040039062,
            frame_id="camera_color_optical_frame",
        )

    @classmethod
    def default_lite3_depth(cls) -> "CameraIntrinsics":
        return cls(
            width=424,
            height=240,
            fx=212.4683837890625,
            fy=212.4683837890625,
            cx=215.07064819335938,
            cy=123.10626983642578,
            frame_id="camera_depth_optical_frame",
        )


@dataclass
class DepthColorExtrinsics:
    """Rigid transform from depth optical frame to color optical frame."""

    rotation: np.ndarray  # (3, 3) row-major
    translation: np.ndarray  # (3,) meters

    @classmethod
    def from_extrinsics_msg(cls, msg) -> "DepthColorExtrinsics":
        rot = np.asarray(msg.rotation, dtype=np.float64).reshape(3, 3)
        trans = np.asarray(msg.translation, dtype=np.float64).reshape(3)
        return cls(rotation=rot, translation=trans)

    @classmethod
    def default_lite3(cls) -> "DepthColorExtrinsics":
        # Calibrated values observed on /camera/extrinsics/depth_to_color during Phase 1.1 audit
        rot = np.array(
            [
                [0.9998443126678467, -0.016847562044858932, -0.005248815752565861],
                [0.0168735571205616, 0.9998453855514526, 0.00494827376678586],
                [0.005164637695997953, -0.005036069080233574, 0.9999739527702332],
            ],
            dtype=np.float64,
        )
        trans = np.array(
            [0.015109986998140812, -5.082897041575052e-05, 0.00019707944011315703],
            dtype=np.float64,
        )
        return cls(rotation=rot, translation=trans)


@dataclass
class ProjectedDepthCloud:
    """Depth points projected into color pixel coordinates + 3D coords in color_optical_frame."""

    u_color: np.ndarray  # (K,) float32
    v_color: np.ndarray  # (K,) float32
    pts_color_optical: np.ndarray  # (K, 3) float32


@dataclass
class Box3DEstimate:
    """3D foreground point estimate for a 2D bounding box in color_optical_frame."""

    xyz_optical: np.ndarray  # (3,) float64 [X, Y, Z]
    num_points: int
    num_inliers: int
    z_p25: float
    z_iqr: float


class DepthToColorProjector:
    """Registers unaligned RealSense depth frames into color image coordinates."""

    def __init__(
        self,
        min_depth: float = 0.35,
        max_depth: float = 6.0,
        min_roi_points: int = 15,
    ):
        self.min_depth = float(min_depth)
        self.max_depth = float(max_depth)
        self.min_roi_points = int(min_roi_points)

        self.color_intrinsics: Optional[CameraIntrinsics] = None
        self.depth_intrinsics: Optional[CameraIntrinsics] = None
        self.extrinsics: DepthColorExtrinsics = DepthColorExtrinsics.default_lite3()

        self._xn_d: Optional[np.ndarray] = None
        self._yn_d: Optional[np.ndarray] = None

    def set_camera_models(
        self,
        color_intrinsics: CameraIntrinsics,
        depth_intrinsics: CameraIntrinsics,
        extrinsics: Optional[DepthColorExtrinsics] = None,
    ) -> None:
        self.color_intrinsics = color_intrinsics
        self.depth_intrinsics = depth_intrinsics
        if extrinsics is not None:
            self.extrinsics = extrinsics

        u = np.arange(depth_intrinsics.width, dtype=np.float32)
        v = np.arange(depth_intrinsics.height, dtype=np.float32)
        uu, vv = np.meshgrid(u, v)
        self._xn_d = (uu - float(depth_intrinsics.cx)) / float(depth_intrinsics.fx)
        self._yn_d = (vv - float(depth_intrinsics.cy)) / float(depth_intrinsics.fy)

    def is_ready(self) -> bool:
        return (
            self.color_intrinsics is not None
            and self.depth_intrinsics is not None
            and self._xn_d is not None
        )

    def project_depth_frame(self, depth_image: np.ndarray) -> ProjectedDepthCloud:
        """Project a depth frame (uint16 mm or float32 m) into color image pixel space."""
        if not self.is_ready():
            raise RuntimeError("Camera models not set on DepthToColorProjector")

        if depth_image.dtype == np.uint16:
            z_d = depth_image.astype(np.float32) * 0.001
        else:
            z_d = depth_image.astype(np.float32, copy=False)

        if z_d.shape != self._xn_d.shape:
            raise ValueError(
                f"Depth image shape {z_d.shape} does not match depth camera_info {self._xn_d.shape}"
            )

        valid = np.isfinite(z_d) & (z_d >= self.min_depth) & (z_d <= self.max_depth)
        if not np.any(valid):
            return ProjectedDepthCloud(
                u_color=np.empty((0,), dtype=np.float32),
                v_color=np.empty((0,), dtype=np.float32),
                pts_color_optical=np.empty((0, 3), dtype=np.float32),
            )

        z_v = z_d[valid]
        x_d = self._xn_d[valid] * z_v
        y_d = self._yn_d[valid] * z_v
        pts_d = np.column_stack((x_d, y_d, z_v))

        rot = self.extrinsics.rotation.astype(np.float32)
        trans = self.extrinsics.translation.astype(np.float32)
        pts_c = pts_d @ rot.T + trans

        zc = pts_c[:, 2]
        pos = zc > 0.05
        if not np.any(pos):
            return ProjectedDepthCloud(
                u_color=np.empty((0,), dtype=np.float32),
                v_color=np.empty((0,), dtype=np.float32),
                pts_color_optical=np.empty((0, 3), dtype=np.float32),
            )

        pts_c = pts_c[pos]
        zc = zc[pos]
        ci = self.color_intrinsics
        u_c = ci.fx * (pts_c[:, 0] / zc) + ci.cx
        v_c = ci.fy * (pts_c[:, 1] / zc) + ci.cy

        in_img = (u_c >= 0.0) & (u_c < float(ci.width)) & (v_c >= 0.0) & (v_c < float(ci.height))
        return ProjectedDepthCloud(
            u_color=u_c[in_img],
            v_color=v_c[in_img],
            pts_color_optical=pts_c[in_img],
        )

    def estimate_box_3d(
        self,
        cloud: ProjectedDepthCloud,
        tlbr: Tuple[float, float, float, float],
    ) -> Optional[Box3DEstimate]:
        """Estimate robust 3D foreground centroid for a 2D bbox [x1, y1, x2, y2]."""
        if len(cloud.u_color) == 0:
            return None

        x1, y1, x2, y2 = [float(v) for v in tlbr]
        w = max(1.0, x2 - x1)
        h = max(1.0, y2 - y1)

        # Interior ROI tailored for Lite 3's low-angle leg/hip view:
        # trims outer horizontal edges & bottom shoes/floor reflection
        rx1 = x1 + 0.15 * w
        rx2 = x2 - 0.15 * w
        ry1 = y1 + 0.05 * h
        ry2 = y2 - 0.20 * h

        mask = (
            (cloud.u_color >= rx1)
            & (cloud.u_color <= rx2)
            & (cloud.v_color >= ry1)
            & (cloud.v_color <= ry2)
        )
        pts = cloud.pts_color_optical[mask]
        if len(pts) < self.min_roi_points:
            mask_full = (
                (cloud.u_color >= x1)
                & (cloud.u_color <= x2)
                & (cloud.v_color >= y1)
                & (cloud.v_color <= y2)
            )
            pts = cloud.pts_color_optical[mask_full]
            if len(pts) < self.min_roi_points:
                return None

        # Foreground cluster anchor: 10th percentile resists background walls visible
        # between spread legs at 2-4m while rejecting single-pixel near outliers
        z_vals = pts[:, 2]
        z_anchor = float(np.percentile(z_vals, 10))
        inlier_mask = (z_vals >= z_anchor - 0.10) & (z_vals <= z_anchor + 0.28)
        inliers = pts[inlier_mask]
        if len(inliers) < max(5, self.min_roi_points // 2):
            return None

        xyz_med = np.median(inliers, axis=0).astype(np.float64)
        q25, q75 = np.percentile(inliers[:, 2], [25, 75])
        return Box3DEstimate(
            xyz_optical=xyz_med,
            num_points=int(len(pts)),
            num_inliers=int(len(inliers)),
            z_p25=z_anchor,
            z_iqr=float(q75 - q25),
        )


def rpy_to_rotation_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Create 3x3 rotation matrix from intrinsic ZYX (roll, pitch, yaw) radians."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)

    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=np.float64)
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float64)
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return rz @ ry @ rx


def optical_to_base_link_matrix(
    camera_x: float = 0.28,
    camera_y: float = 0.0,
    camera_z: float = 0.10,
    roll: float = 0.0,
    pitch: float = 0.0,
    yaw: float = 0.0,
) -> np.ndarray:
    """4x4 homogeneous transform from camera_color_optical_frame to base_link."""
    # Optical frame (X right, Y down, Z forward) -> ROS camera_link (X forward, Y left, Z up)
    r_opt_to_link = np.array(
        [
            [0.0, 0.0, 1.0],
            [-1.0, 0.0, 0.0],
            [0.0, -1.0, 0.0],
        ],
        dtype=np.float64,
    )
    r_mount = rpy_to_rotation_matrix(roll, pitch, yaw)
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = r_mount @ r_opt_to_link
    mat[:3, 3] = [camera_x, camera_y, camera_z]
    return mat


def transform_point_matrix(mat_4x4: np.ndarray, point_xyz: np.ndarray) -> np.ndarray:
    """Apply a 4x4 homogeneous transform to a 3D point."""
    p = np.asarray(point_xyz, dtype=np.float64).reshape(3)
    return mat_4x4[:3, :3] @ p + mat_4x4[:3, 3]


def transform_point_tf2(
    tf_buffer,
    point_xyz: Tuple[float, float, float],
    source_frame: str,
    target_frame: str,
    stamp,
    timeout_sec: float = 0.08,
) -> Optional[np.ndarray]:
    """Transform a 3D point using ROS tf2_ros.Buffer with Time(0) fallback."""
    import rospy
    import tf2_geometry_msgs  # noqa: F401
    from geometry_msgs.msg import PointStamped

    ps = PointStamped()
    ps.header.frame_id = source_frame
    ps.header.stamp = stamp
    ps.point.x = float(point_xyz[0])
    ps.point.y = float(point_xyz[1])
    ps.point.z = float(point_xyz[2])

    try:
        out = tf_buffer.transform(ps, target_frame, rospy.Duration(timeout_sec))
        return np.array([out.point.x, out.point.y, out.point.z], dtype=np.float64)
    except Exception:
        try:
            ps.header.stamp = rospy.Time(0)
            out = tf_buffer.transform(ps, target_frame, rospy.Duration(timeout_sec))
            return np.array([out.point.x, out.point.y, out.point.z], dtype=np.float64)
        except Exception:
            return None
