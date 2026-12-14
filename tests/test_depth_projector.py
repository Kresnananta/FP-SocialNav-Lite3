"""Unit tests for unaligned RealSense depth_to_color projection and transforms."""

from typing import Tuple

import numpy as np

from lite3_social_nav.depth_projector import (
    CameraIntrinsics,
    DepthColorExtrinsics,
    DepthToColorProjector,
    optical_to_base_link_matrix,
    transform_point_matrix,
)


def _synth_depth_from_color_box(
    color_intr: CameraIntrinsics,
    depth_intr: CameraIntrinsics,
    extr: DepthColorExtrinsics,
    target_xyz_color: np.ndarray,
    box_half_wh: Tuple[float, float],
) -> tuple:
    """Synthesize a uint16 depth image containing a planar human patch in color space."""
    X_t, Y_t, Z_t = [float(v) for v in target_xyz_color]
    u_center = color_intr.fx * (X_t / Z_t) + color_intr.cx
    v_center = color_intr.fy * (Y_t / Z_t) + color_intr.cy
    hw, hh = box_half_wh
    bbox = (u_center - hw, v_center - hh, u_center + hw, v_center + hh)

    # Project each depth pixel into color frame and fill Z_t if it falls inside bbox
    depth_mm = np.zeros((depth_intr.height, depth_intr.width), dtype=np.uint16)
    u_d, v_d = np.meshgrid(
        np.arange(depth_intr.width, dtype=np.float64),
        np.arange(depth_intr.height, dtype=np.float64),
    )
    xn_d = (u_d - depth_intr.cx) / depth_intr.fx
    yn_d = (v_d - depth_intr.cy) / depth_intr.fy
    pts_d = np.stack([xn_d * Z_t, yn_d * Z_t, np.full_like(xn_d, Z_t)], axis=-1)
    pts_c = pts_d @ extr.rotation.T + extr.translation
    u_c = color_intr.fx * (pts_c[..., 0] / pts_c[..., 2]) + color_intr.cx
    v_c = color_intr.fy * (pts_c[..., 1] / pts_c[..., 2]) + color_intr.cy

    inside = (u_c >= bbox[0]) & (u_c <= bbox[2]) & (v_c >= bbox[1]) & (v_c <= bbox[3])
    # Compensate slight extrinsics Z translation so color-frame Z matches target Z_t
    z_d_fill = Z_t - extr.translation[2]
    depth_mm[inside] = int(round(z_d_fill * 1000.0))
    return depth_mm, bbox, inside


def test_unaligned_fov_deprojection_accuracy():
    color_intr = CameraIntrinsics.default_lite3_color()
    depth_intr = CameraIntrinsics.default_lite3_depth()
    extr = DepthColorExtrinsics.default_lite3()

    proj = DepthToColorProjector(min_depth=0.35, max_depth=6.0, min_roi_points=10)
    proj.set_camera_models(color_intr, depth_intr, extr)

    target = np.array([0.40, 0.10, 2.50], dtype=np.float64)
    depth_mm, bbox, _ = _synth_depth_from_color_box(
        color_intr, depth_intr, extr, target, (45.0, 110.0)
    )

    cloud = proj.project_depth_frame(depth_mm)
    est = proj.estimate_box_3d(cloud, bbox)
    assert est is not None
    assert est.num_inliers >= 10
    # X (lateral) and Z (depth) are centered symmetrically; Y reflects the upper-shifted ROI
    assert abs(est.xyz_optical[0] - target[0]) < 0.015
    assert abs(est.xyz_optical[2] - target[2]) < 0.015
    assert abs(est.xyz_optical[1] - target[1]) < 0.10


def test_foreground_slab_rejects_background_between_legs():
    color_intr = CameraIntrinsics.default_lite3_color()
    depth_intr = CameraIntrinsics.default_lite3_depth()
    extr = DepthColorExtrinsics.default_lite3()

    proj = DepthToColorProjector(min_depth=0.35, max_depth=6.0, min_roi_points=10)
    proj.set_camera_models(color_intr, depth_intr, extr)

    target = np.array([-0.20, 0.05, 2.00], dtype=np.float64)
    depth_mm, bbox, inside = _synth_depth_from_color_box(
        color_intr, depth_intr, extr, target, (50.0, 120.0)
    )

    # Replace middle 40% of horizontal pixels (gap between legs) with 5.0m background wall
    cols = np.arange(depth_intr.width)[None, :]
    mid_col = int(np.mean(np.where(inside)[1]))
    gap_mask = inside & (np.abs(cols - mid_col) <= 7)
    depth_mm[gap_mask] = 5000

    cloud = proj.project_depth_frame(depth_mm)
    est = proj.estimate_box_3d(cloud, bbox)
    assert est is not None
    assert abs(est.xyz_optical[2] - 2.00) < 0.03


def test_invalid_and_empty_depth_returns_none():
    color_intr = CameraIntrinsics.default_lite3_color()
    depth_intr = CameraIntrinsics.default_lite3_depth()
    proj = DepthToColorProjector(min_depth=0.35, max_depth=6.0, min_roi_points=15)
    proj.set_camera_models(color_intr, depth_intr, DepthColorExtrinsics.default_lite3())

    # All zeros
    cloud_zero = proj.project_depth_frame(np.zeros((240, 424), dtype=np.uint16))
    assert proj.estimate_box_3d(cloud_zero, (200, 100, 350, 400)) is None

    # Out-of-range (7.5 m > max_depth 6.0 m)
    depth_far = np.full((240, 424), 7500, dtype=np.uint16)
    cloud_far = proj.project_depth_frame(depth_far)
    assert proj.estimate_box_3d(cloud_far, (200, 100, 350, 400)) is None


def test_optical_to_base_link_transform():
    mat = optical_to_base_link_matrix(camera_x=0.28, camera_y=0.0, camera_z=0.10)
    # 2.0 m straight ahead in optical frame -> base_link x = 2.28, y = 0.0, z = 0.10
    p_ahead = transform_point_matrix(mat, np.array([0.0, 0.0, 2.0]))
    assert np.allclose(p_ahead, [2.28, 0.0, 0.10], atol=1e-6)

    # +0.5 m right in optical frame -> base_link y = -0.5 (right in ROS base_link)
    p_right = transform_point_matrix(mat, np.array([0.5, 0.0, 2.0]))
    assert np.allclose(p_right, [2.28, -0.5, 0.10], atol=1e-6)
