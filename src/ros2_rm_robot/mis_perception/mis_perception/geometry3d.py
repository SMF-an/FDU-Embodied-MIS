from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .intrinsics import Intrinsics


@dataclass
class PointStats:
    valid: bool
    centroid_camera_m: np.ndarray | None
    median_camera_m: np.ndarray | None
    # Depth-valid pixels in the whole mask, before the MAD filter and before any
    # sampling cap, so this is the true count to report to consumers.
    valid_points: int
    total_pixels: int
    valid_ratio: float
    depth_median_m: float | None
    depth_mad_m: float | None
    # The points the centroid and median were taken from, i.e. after the MAD
    # filter. Callers that need the same set (the obstacle bounding boxes) should
    # use these rather than re-deriving them.
    points: np.ndarray | None = None
    # Size of the point set above, which is what the statistics actually saw. It
    # can be smaller than valid_points when the mask exceeded the sampling cap.
    filtered_points: int = 0


def pixel_to_camera_xyz(u: int, v: int, depth_m: float, intr: Intrinsics) -> np.ndarray | None:
    if depth_m <= 0 or not np.isfinite(depth_m):
        return None
    x = (float(u) - intr.cx) * depth_m / intr.fx
    y = (float(v) - intr.cy) * depth_m / intr.fy
    return np.array([x, y, depth_m], dtype=np.float32)


def mask_to_points(
    mask: np.ndarray,
    depth_m: np.ndarray,
    intr: Intrinsics,
    min_depth_m: float = 0.03,
    max_depth_m: float = 0.45,
    max_points: int = 50000,
) -> np.ndarray:
    if mask.dtype != np.bool_:
        mask = mask.astype(bool)

    valid = mask & np.isfinite(depth_m) & (depth_m >= min_depth_m) & (depth_m <= max_depth_m)
    ys, xs = np.nonzero(valid)
    if xs.size == 0:
        return np.empty((0, 3), dtype=np.float32)

    if xs.size > max_points:
        idx = np.linspace(0, xs.size - 1, max_points).astype(np.int64)
        xs = xs[idx]
        ys = ys[idx]

    z = depth_m[ys, xs].astype(np.float32)
    x = (xs.astype(np.float32) - intr.cx) * z / intr.fx
    y = (ys.astype(np.float32) - intr.cy) * z / intr.fy
    return np.column_stack((x, y, z)).astype(np.float32)


def robust_mask_stats(
    mask: np.ndarray,
    depth_m: np.ndarray,
    intr: Intrinsics,
    min_depth_m: float = 0.03,
    max_depth_m: float = 0.45,
) -> PointStats:
    """Yield both the centroid and the median of a mask's depth-valid points.

    The median is the value the node publishes as position_camera: it ignores
    the stray background points that survive the mask. The centroid is kept
    alongside it as a secondary signal. The two agree whenever the mask is one
    flat layer, or two layers where either holds a clear majority (there the
    MAD filter drops the minority outright, leaving a single layer). They
    diverge when the surface is curved or the layers are spread asymmetrically,
    which is the case worth flagging: a large gap means the mask is not
    measuring a single surface.
    """
    if mask.dtype != np.bool_:
        mask = mask.astype(bool)
    total_pixels = int(np.count_nonzero(mask))

    # Count the depth-valid pixels over the whole mask, but only project a
    # bounded sample of them into 3D. The count is what consumers see, so it must
    # not be limited by the sampling cap.
    valid = mask & np.isfinite(depth_m) & (depth_m >= min_depth_m) & (depth_m <= max_depth_m)
    valid_points = int(np.count_nonzero(valid))
    valid_ratio = float(valid_points / total_pixels) if total_pixels else 0.0
    if valid_points < 20:
        return PointStats(False, None, None, valid_points, total_pixels, valid_ratio, None, None)

    z_valid = depth_m[valid].astype(np.float32)
    z_med = float(np.median(z_valid))
    mad = float(np.median(np.abs(z_valid - z_med)))

    points = mask_to_points(mask, depth_m, intr, min_depth_m=min_depth_m, max_depth_m=max_depth_m)
    if points.shape[0] < 20:
        return PointStats(False, None, None, valid_points, total_pixels, valid_ratio, z_med, mad)

    keep = np.abs(points[:, 2] - z_med) <= max(0.004, 3.0 * mad)
    filtered = points[keep]
    if filtered.shape[0] < 20:
        filtered = points

    return PointStats(
        True,
        np.mean(filtered, axis=0).astype(np.float32),
        np.median(filtered, axis=0).astype(np.float32),
        valid_points,
        total_pixels,
        valid_ratio,
        z_med,
        mad,
        filtered,
        int(filtered.shape[0]),
    )
