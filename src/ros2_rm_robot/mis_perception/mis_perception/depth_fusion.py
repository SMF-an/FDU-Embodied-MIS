from __future__ import annotations

from collections.abc import Sequence

import cv2
import numpy as np


def masked_median_depth(depth_stack: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Fuse a stack of depth frames with a per-pixel median.

    depth_stack has shape (frames, height, width) in meters, with 0 or non-finite
    marking invalid pixels. Returns the fused depth, how many frames were valid
    per pixel, and the temporal MAD of the fused value.
    """
    valid = np.isfinite(depth_stack) & (depth_stack > 0)
    valid_count = valid.sum(axis=0).astype(np.uint16)
    has_depth = valid_count > 0
    fused = np.zeros(depth_stack.shape[1:], dtype=np.float32)
    mad = np.zeros(depth_stack.shape[1:], dtype=np.float32)
    if np.any(has_depth):
        masked = np.where(valid[:, has_depth], depth_stack[:, has_depth], np.nan)
        fused_values = np.nanmedian(masked, axis=0).astype(np.float32)
        mad_values = np.nanmedian(np.abs(masked - fused_values[None, :]), axis=0).astype(np.float32)
        fused[has_depth] = np.where(np.isfinite(fused_values), fused_values, 0.0)
        mad[has_depth] = np.where(np.isfinite(mad_values), mad_values, 0.0)
    return fused, valid_count, mad


def fuse_depth_frames(
    frames: Sequence[np.ndarray],
    min_valid_ratio: float = 0.35,
    max_mad_m: float = 0.015,
) -> np.ndarray | None:
    """Median-fuse recent depth frames, dropping pixels that disagree over time.

    A pixel is kept only when at least min_valid_ratio of the buffered frames
    saw it and its temporal MAD stays under max_mad_m. Dropped pixels become 0
    so the rest of the pipeline treats them as missing rather than measuring
    an interpolated value. Returns None when there are no frames at all.
    """
    if not frames:
        return None
    if len(frames) == 1:
        return frames[0].astype(np.float32, copy=True)

    stack = np.stack(frames).astype(np.float32)
    fused, valid_count, mad = masked_median_depth(stack)
    min_valid = max(1, int(round(min_valid_ratio * len(frames))))
    keep = (valid_count >= min_valid) & (mad <= max_mad_m)
    fused[~keep] = 0.0
    return fused


def smooth_depth_bilateral(depth_m: np.ndarray, sigma_depth_mm: float, sigma_space_px: float) -> np.ndarray:
    valid = np.isfinite(depth_m) & (depth_m > 0)
    if not np.any(valid):
        return depth_m
    filled = depth_m.astype(np.float32, copy=True)
    median_m = float(np.median(filled[valid]))
    filled[~valid] = median_m
    smoothed_mm = cv2.bilateralFilter(
        filled * 1000.0,
        d=0,
        sigmaColor=max(0.1, float(sigma_depth_mm)),
        sigmaSpace=max(0.1, float(sigma_space_px)),
    )
    smoothed = (smoothed_mm / 1000.0).astype(np.float32)
    smoothed[~valid] = 0.0
    return smoothed
