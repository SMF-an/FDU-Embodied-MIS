"""Local 3D coordinate frame and cut plan for a lesion.

The frame's origin is the lesion center projected onto a plane fitted to the
tissue around it. Local +Z points away from that plane, toward the lesion
protrusion, so the cut plan can approach along a surface normal instead of a
tool axis.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .geometry3d import mask_to_points, robust_mask_stats
from .intrinsics import Intrinsics


class LesionFrameUnavailable(RuntimeError):
    """Raised when the mask or the surrounding surface cannot support a frame."""


@dataclass
class LocalFrameResult:
    center_px: tuple[int, int]
    origin_camera_m: np.ndarray
    x_axis_camera: np.ndarray
    y_axis_camera: np.ndarray
    z_axis_camera: np.ndarray
    T_local_camera: np.ndarray
    T_camera_local: np.ndarray
    lesion_points_camera: np.ndarray
    lesion_points_local: np.ndarray
    plane_points_camera: np.ndarray
    height_min_m: float
    height_max_m: float
    height_range_m: float
    size_xyz_m: np.ndarray
    voxel_occupied: int
    plane_inlier_ratio: float


def points_from_mask(
    depth_m: np.ndarray,
    intr: Intrinsics,
    mask: np.ndarray,
    min_depth_m: float,
    max_depth_m: float,
) -> tuple[np.ndarray, np.ndarray]:
    valid = mask & np.isfinite(depth_m) & (depth_m >= min_depth_m) & (depth_m <= max_depth_m)
    ys, xs = np.nonzero(valid)
    if xs.size == 0:
        return np.empty((0, 3), dtype=np.float32), np.empty((0, 2), dtype=np.int32)
    z = depth_m[ys, xs].astype(np.float32)
    x = (xs.astype(np.float32) - intr.cx) * z / intr.fx
    y = (ys.astype(np.float32) - intr.cy) * z / intr.fy
    return np.column_stack((x, y, z)).astype(np.float32), np.column_stack((xs, ys)).astype(np.int32)


def disk_mask(shape: tuple[int, int], center: tuple[int, int], radius_px: float) -> np.ndarray:
    yy, xx = np.indices(shape)
    return ((xx - center[0]) ** 2 + (yy - center[1]) ** 2) <= radius_px ** 2


def ring_mask(
    shape: tuple[int, int], center: tuple[int, int], inner_px: float, outer_px: float
) -> np.ndarray:
    yy, xx = np.indices(shape)
    rr = (xx - center[0]) ** 2 + (yy - center[1]) ** 2
    return (rr >= inner_px ** 2) & (rr <= outer_px ** 2)


def robust_plane_pca(points: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    centroid = np.median(points, axis=0)
    centered = points - centroid
    _, _, vh = np.linalg.svd(centered, full_matrices=False)
    normal = vh[-1]
    normal = normal / max(np.linalg.norm(normal), 1e-12)
    return centroid.astype(np.float32), normal.astype(np.float32)


def fit_plane_ransac(
    points: np.ndarray, threshold_m: float, iterations: int
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Fit a plane to the surface around the lesion.

    The seed is fixed so a given frame always yields the same plane; a random
    seed would make the published cut target jitter between identical frames.
    """
    if points.shape[0] < 30:
        raise LesionFrameUnavailable(f"plane ring has {points.shape[0]} points, need 30")
    rng = np.random.default_rng(7)
    best_inliers = None
    best_count = -1
    n = points.shape[0]
    for _ in range(max(1, iterations)):
        ids = rng.choice(n, size=3, replace=False)
        p0, p1, p2 = points[ids]
        normal = np.cross(p1 - p0, p2 - p0)
        norm = np.linalg.norm(normal)
        if norm < 1e-8:
            continue
        normal /= norm
        dist = np.abs((points - p0) @ normal)
        inliers = dist <= threshold_m
        count = int(np.count_nonzero(inliers))
        if count > best_count:
            best_count = count
            best_inliers = inliers
    if best_inliers is None or best_count < 20:
        centroid, normal = robust_plane_pca(points)
        dist = np.abs((points - centroid) @ normal)
        best_inliers = dist <= max(threshold_m * 2.0, 0.005)
    inlier_points = points[best_inliers]
    if inlier_points.shape[0] < 20:
        inlier_points = points
    centroid, normal = robust_plane_pca(inlier_points)
    return centroid, normal, inlier_points


def build_axes(
    normal: np.ndarray,
    center_xyz: np.ndarray,
    center_px: tuple[int, int],
    intr: Intrinsics,
    lesion_points: np.ndarray,
    plane_origin: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    z_axis = normal / max(np.linalg.norm(normal), 1e-12)
    signed = (lesion_points - plane_origin) @ z_axis
    if np.percentile(signed, 90) < abs(np.percentile(signed, 10)):
        z_axis = -z_axis
        signed = -signed

    origin = center_xyz - ((center_xyz - plane_origin) @ z_axis) * z_axis
    # Camera pixel +x direction projected onto the local plane. This keeps the
    # local x axis tied to the image, so the published frame is stable as the
    # camera re-aims instead of spinning with the fitted normal.
    z_ref = max(float(center_xyz[2]), 1e-6)
    p_right = np.array(
        [
            (center_px[0] + 1.0 - intr.cx) * z_ref / intr.fx,
            (center_px[1] - intr.cy) * z_ref / intr.fy,
            z_ref,
        ],
        dtype=np.float32,
    )
    p_center = np.array(
        [
            (center_px[0] - intr.cx) * z_ref / intr.fx,
            (center_px[1] - intr.cy) * z_ref / intr.fy,
            z_ref,
        ],
        dtype=np.float32,
    )
    x_axis = p_right - p_center
    x_axis = x_axis - np.dot(x_axis, z_axis) * z_axis
    if np.linalg.norm(x_axis) < 1e-8:
        x_axis = np.cross(np.array([0.0, 1.0, 0.0], dtype=np.float32), z_axis)
    x_axis = x_axis / max(np.linalg.norm(x_axis), 1e-12)
    y_axis = np.cross(z_axis, x_axis)
    y_axis = y_axis / max(np.linalg.norm(y_axis), 1e-12)
    x_axis = np.cross(y_axis, z_axis)
    x_axis = x_axis / max(np.linalg.norm(x_axis), 1e-12)
    return (
        origin.astype(np.float32),
        x_axis.astype(np.float32),
        y_axis.astype(np.float32),
        z_axis.astype(np.float32),
    )


def make_transforms(
    origin: np.ndarray, x_axis: np.ndarray, y_axis: np.ndarray, z_axis: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    r_camera_local = np.column_stack([x_axis, y_axis, z_axis]).astype(np.float32)
    t_camera_local = origin.astype(np.float32)
    T_camera_local = np.eye(4, dtype=np.float32)
    T_camera_local[:3, :3] = r_camera_local
    T_camera_local[:3, 3] = t_camera_local
    T_local_camera = np.eye(4, dtype=np.float32)
    T_local_camera[:3, :3] = r_camera_local.T
    T_local_camera[:3, 3] = -r_camera_local.T @ t_camera_local
    return T_local_camera, T_camera_local


def transform_points(points: np.ndarray, T_local_camera: np.ndarray) -> np.ndarray:
    """Transform camera-frame points into the local frame.

    Note the argument order: the transform is second here, while
    stl_constraints._transform_points takes it first. This module keeps the
    original demo signature so the ported cut-planning code reads unchanged.
    """
    if points.size == 0:
        return points.reshape(0, 3)
    return (points @ T_local_camera[:3, :3].T) + T_local_camera[:3, 3]


def voxelize(points_local: np.ndarray, voxel_size_m: float) -> tuple[np.ndarray, np.ndarray]:
    lo = np.min(points_local, axis=0)
    hi = np.max(points_local, axis=0)
    dims = np.maximum(1, np.ceil((hi - lo) / voxel_size_m).astype(int) + 1)
    if np.any(dims > 400):
        raise LesionFrameUnavailable(f"voxel grid too large: {dims.tolist()}")
    ids = np.floor((points_local - lo) / voxel_size_m).astype(int)
    ids = np.clip(ids, 0, dims - 1)
    grid = np.zeros(tuple(int(x) for x in dims), dtype=bool)
    grid[ids[:, 0], ids[:, 1], ids[:, 2]] = True
    return grid, lo.astype(np.float32)


def make_pose(rotation: np.ndarray, translation: np.ndarray) -> np.ndarray:
    pose = np.eye(4, dtype=np.float32)
    pose[:3, :3] = rotation.astype(np.float32)
    pose[:3, 3] = translation.astype(np.float32)
    return pose


def local_to_camera_point(point_local: np.ndarray, T_camera_local: np.ndarray) -> np.ndarray:
    return T_camera_local[:3, :3] @ point_local + T_camera_local[:3, 3]


def local_rotation_to_camera(rotation_local: np.ndarray, T_camera_local: np.ndarray) -> np.ndarray:
    return T_camera_local[:3, :3] @ rotation_local


def rotation_to_quaternion(rotation: np.ndarray) -> np.ndarray:
    """Convert a 3x3 rotation matrix to a (x, y, z, w) quaternion."""
    matrix = np.asarray(rotation, dtype=np.float64)
    trace = float(np.trace(matrix))
    if trace > 0.0:
        scale = np.sqrt(trace + 1.0) * 2.0
        w = 0.25 * scale
        x = (matrix[2, 1] - matrix[1, 2]) / scale
        y = (matrix[0, 2] - matrix[2, 0]) / scale
        z = (matrix[1, 0] - matrix[0, 1]) / scale
    elif matrix[0, 0] > matrix[1, 1] and matrix[0, 0] > matrix[2, 2]:
        scale = np.sqrt(1.0 + matrix[0, 0] - matrix[1, 1] - matrix[2, 2]) * 2.0
        w = (matrix[2, 1] - matrix[1, 2]) / scale
        x = 0.25 * scale
        y = (matrix[0, 1] + matrix[1, 0]) / scale
        z = (matrix[0, 2] + matrix[2, 0]) / scale
    elif matrix[1, 1] > matrix[2, 2]:
        scale = np.sqrt(1.0 + matrix[1, 1] - matrix[0, 0] - matrix[2, 2]) * 2.0
        w = (matrix[0, 2] - matrix[2, 0]) / scale
        x = (matrix[0, 1] + matrix[1, 0]) / scale
        y = 0.25 * scale
        z = (matrix[1, 2] + matrix[2, 1]) / scale
    else:
        scale = np.sqrt(1.0 + matrix[2, 2] - matrix[0, 0] - matrix[1, 1]) * 2.0
        w = (matrix[1, 0] - matrix[0, 1]) / scale
        x = (matrix[0, 2] + matrix[2, 0]) / scale
        y = (matrix[1, 2] + matrix[2, 1]) / scale
        z = 0.25 * scale
    quaternion = np.array([x, y, z, w], dtype=np.float64)
    norm = np.linalg.norm(quaternion)
    if norm < 1e-12:
        return np.array([0.0, 0.0, 0.0, 1.0])
    return quaternion / norm


def estimate_cut_plan(
    lesion_local: np.ndarray,
    T_camera_local: np.ndarray,
    apex_percentile: float,
    approach_height_m: float,
    cut_depth_m: float,
) -> dict[str, object]:
    if lesion_local.shape[0] < 30:
        raise LesionFrameUnavailable(f"lesion has {lesion_local.shape[0]} points, need 30")

    # A single topmost point is noise; take a robust percentile instead.
    apex_threshold = float(np.percentile(lesion_local[:, 2], np.clip(apex_percentile, 50.0, 100.0)))
    top_points = lesion_local[lesion_local[:, 2] >= apex_threshold]
    if top_points.shape[0] < 5:
        top_points = lesion_local[np.argsort(lesion_local[:, 2])[-5:]]
    apex_local = np.median(top_points, axis=0).astype(np.float32)

    footprint = lesion_local[:, :2]
    footprint_center = np.median(footprint, axis=0)
    centered = footprint - footprint_center
    _, _, vh = np.linalg.svd(centered, full_matrices=False)
    cut_x = vh[0].astype(np.float32)
    if np.linalg.norm(cut_x) < 1e-8:
        cut_x = np.array([1.0, 0.0], dtype=np.float32)
    cut_x = cut_x / max(np.linalg.norm(cut_x), 1e-12)
    cut_y = np.array([-cut_x[1], cut_x[0]], dtype=np.float32)

    # Tool frame convention: +X is the suggested in-plane cut direction,
    # +Y is lateral in that plane, +Z points toward the tissue (-local Z).
    tool_x_local = np.array([cut_x[0], cut_x[1], 0.0], dtype=np.float32)
    tool_y_local = np.array([cut_y[0], cut_y[1], 0.0], dtype=np.float32)
    tool_z_local = np.array([0.0, 0.0, -1.0], dtype=np.float32)
    R_tool_local = np.column_stack([tool_x_local, tool_y_local, tool_z_local]).astype(np.float32)

    cut_target_local = apex_local.copy()
    cut_target_local[2] = max(0.0, float(apex_local[2] - cut_depth_m))
    pre_cut_local = cut_target_local + np.array([0.0, 0.0, approach_height_m], dtype=np.float32)

    R_tool_camera = local_rotation_to_camera(R_tool_local, T_camera_local)
    cut_target_camera = local_to_camera_point(cut_target_local, T_camera_local)
    pre_cut_camera = local_to_camera_point(pre_cut_local, T_camera_local)
    apex_camera = local_to_camera_point(apex_local, T_camera_local)

    footprint_extent = np.percentile(footprint @ np.column_stack([cut_x, cut_y]), 99, axis=0) - np.percentile(
        footprint @ np.column_stack([cut_x, cut_y]), 1, axis=0
    )
    return {
        "apex_local_m": apex_local.tolist(),
        "apex_camera_m": apex_camera.tolist(),
        "cut_target_local_m": cut_target_local.tolist(),
        "cut_target_camera_m": cut_target_camera.tolist(),
        "pre_cut_local_m": pre_cut_local.tolist(),
        "pre_cut_camera_m": pre_cut_camera.tolist(),
        "R_tool_local": R_tool_local.tolist(),
        "R_tool_camera": R_tool_camera.tolist(),
        "cut_direction_local_xy": tool_x_local.tolist(),
        "cut_lateral_local_xy": tool_y_local.tolist(),
        "tool_approach_direction_local": tool_z_local.tolist(),
        "tool_approach_direction_camera": R_tool_camera[:, 2].tolist(),
        "yaw_in_local_xy_deg": float(np.degrees(np.arctan2(tool_x_local[1], tool_x_local[0]))),
        "footprint_extent_major_minor_mm": (footprint_extent * 1000.0).tolist(),
        "apex_height_mm": float(apex_local[2] * 1000.0),
        "cut_depth_mm": float(cut_depth_m * 1000.0),
        "approach_height_mm": float(approach_height_m * 1000.0),
        "convention": "Tool +Z points along the approach direction toward tissue (-local Z). Tool +X is the suggested in-plane cut direction.",
    }


def build_local_frame_from_mask(
    lesion_mask: np.ndarray,
    depth_m: np.ndarray,
    intr: Intrinsics,
    *,
    min_depth_m: float,
    max_depth_m: float,
    radius_scale: float = 0.30,
    plane_inner_scale: float = 1.25,
    plane_outer_scale: float = 2.5,
    ransac_threshold_m: float = 0.0025,
    ransac_iterations: int = 250,
    voxel_size_m: float = 0.0015,
    apex_percentile: float = 97.0,
    approach_height_m: float = 0.015,
    cut_depth_m: float = 0.001,
    min_points: int = 200,
) -> tuple[LocalFrameResult, dict[str, object]]:
    """Build the lesion local frame and cut plan from one live mask.

    Raises LesionFrameUnavailable with a short reason rather than returning a
    partially filled frame, so the caller reports one clear status line.
    """
    if lesion_mask is None or not np.any(lesion_mask):
        raise LesionFrameUnavailable("no lesion mask")

    ys, xs = np.nonzero(lesion_mask)
    center = (int(round(float(np.mean(xs)))), int(round(float(np.mean(ys)))))
    radius_px = float(np.sqrt(np.count_nonzero(lesion_mask) / np.pi))

    stats = robust_mask_stats(lesion_mask, depth_m, intr, min_depth_m=min_depth_m, max_depth_m=max_depth_m)
    if not stats.valid:
        raise LesionFrameUnavailable("lesion center depth is invalid")

    lesion_points = mask_to_points(
        lesion_mask, depth_m, intr, min_depth_m=min_depth_m, max_depth_m=max_depth_m, max_points=200000
    )
    if lesion_points.shape[0] < min_points:
        raise LesionFrameUnavailable(f"lesion has {lesion_points.shape[0]} 3D points, need {min_points}")

    # The ring just outside the lesion is the tissue the lesion sits on, so its
    # plane is the reference the protrusion height is measured against.
    plane_ring = ring_mask(
        depth_m.shape, center, max(1.0, radius_px * plane_inner_scale), max(2.0, radius_px * plane_outer_scale)
    )
    plane_points, _ = points_from_mask(depth_m, intr, plane_ring, min_depth_m, max_depth_m)
    if plane_points.shape[0] < 30:
        raise LesionFrameUnavailable(f"plane ring has {plane_points.shape[0]} 3D points, need 30")

    plane_origin, plane_normal, plane_inliers = fit_plane_ransac(
        plane_points, ransac_threshold_m, ransac_iterations
    )
    origin, x_axis, y_axis, z_axis = build_axes(
        plane_normal, stats.median_camera_m, center, intr, lesion_points, plane_origin
    )
    T_local_camera, T_camera_local = make_transforms(origin, x_axis, y_axis, z_axis)
    lesion_local = transform_points(lesion_points, T_local_camera)

    heights = lesion_local[:, 2]
    voxel_occupied = 0
    if voxel_size_m > 0.0:
        grid, _ = voxelize(lesion_local, voxel_size_m)
        voxel_occupied = int(np.count_nonzero(grid))

    cut_plan = estimate_cut_plan(
        lesion_local,
        T_camera_local,
        apex_percentile=apex_percentile,
        approach_height_m=approach_height_m,
        cut_depth_m=cut_depth_m,
    )

    result = LocalFrameResult(
        center_px=center,
        origin_camera_m=origin,
        x_axis_camera=x_axis,
        y_axis_camera=y_axis,
        z_axis_camera=z_axis,
        T_local_camera=T_local_camera,
        T_camera_local=T_camera_local,
        lesion_points_camera=lesion_points,
        lesion_points_local=lesion_local,
        plane_points_camera=plane_inliers,
        height_min_m=float(np.min(heights)),
        height_max_m=float(np.max(heights)),
        height_range_m=float(np.max(heights) - np.min(heights)),
        size_xyz_m=(np.percentile(lesion_local, 99, axis=0) - np.percentile(lesion_local, 1, axis=0)).astype(
            np.float32
        ),
        voxel_occupied=voxel_occupied,
        plane_inlier_ratio=float(plane_inliers.shape[0] / max(1, plane_points.shape[0])),
    )
    return result, cut_plan
