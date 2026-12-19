"""YOLO detection backend, interchangeable with PhantomMaterialSegmenter.

The trained detector emits boxes, not masks. This module rasterises those boxes
into the same `predict_all(color_bgr) -> dict[str, np.ndarray]` contract the
rule-based segmenter returns, so the node can switch backends without knowing
which one it holds.

For the lesion, the box is only a starting point: the dome's centre and radius
are recovered by fitting concentric rings inside it, which gives a round mask
rather than a rectangle. That fit is best-effort and falls back to the box.

ultralytics is imported lazily inside YoloSegmenter.__init__. It is not a ROS
dependency and is not installed in the system Python the node runs on, so the
node must still start when only the material backend is used.
"""

from __future__ import annotations

import cv2
import numpy as np

Box = tuple[int, int, int, int]


def load_yolo(weights: str, device: str):
    """Import ultralytics and open the weights, with an actionable error."""
    try:
        from ultralytics import YOLO
    except ImportError as exc:  # pragma: no cover - depends on the environment
        raise RuntimeError(
            "segmenter_backend:=yolo needs the 'ultralytics' package, which is not "
            "installed in this interpreter. Install it with "
            "'/usr/bin/python3 -m pip install ultralytics', or run with "
            "segmenter_backend:=material."
        ) from exc

    model = YOLO(weights)
    if model.task != "detect":
        raise RuntimeError(f"Expected a detect model at '{weights}', got task={model.task}")
    if device:
        try:
            model.to(device)
        except Exception:  # pragma: no cover - device availability is environment specific
            pass
    return model


def clip_box(box: Box, shape: tuple[int, int]) -> Box | None:
    """Clamp a box to the image, returning None when nothing is left of it."""
    height, width = shape[:2]
    x1, y1, x2, y2 = box
    x1, y1 = max(0, min(x1, width - 1)), max(0, min(y1, height - 1))
    x2, y2 = max(0, min(x2, width - 1)), max(0, min(y2, height - 1))
    if x2 <= x1 or y2 <= y1:
        return None
    return x1, y1, x2, y2


def boxes_to_class_masks(
    boxes: list[tuple[str, float, Box]],
    shape: tuple[int, int],
) -> dict[str, np.ndarray]:
    """Rasterise `(class_name, confidence, xyxy)` boxes into bool masks.

    Several boxes of the same class are unioned into one mask, which is what the
    downstream statistics expect: one object per class name.
    """
    height, width = shape[:2]
    masks: dict[str, np.ndarray] = {}
    for name, _confidence, raw_box in boxes:
        box = clip_box(raw_box, shape)
        if box is None:
            continue
        x1, y1, x2, y2 = box
        mask = masks.get(name)
        if mask is None:
            mask = np.zeros((height, width), dtype=bool)
            masks[name] = mask
        mask[y1 : y2 + 1, x1 : x2 + 1] = True
    return masks


def best_lesion_box(boxes: list[tuple[str, float, Box]]) -> tuple[float, Box] | None:
    """Highest-confidence lesion box, or None when the detector found no lesion."""
    best: tuple[float, Box] | None = None
    for name, confidence, box in boxes:
        if name != "lesion":
            continue
        if best is None or confidence > best[0]:
            best = (confidence, box)
    return best


def lesion_circle(frame_bgr: np.ndarray, box: Box) -> tuple[int, int, int] | None:
    """Centre and radius of the round red dome inside the YOLO lesion box.

    The glare sits uphill of the middle, so the brightest pixel is not the
    centre. The grooves are concentric in hue/saturation/value, and the search
    picks the point where that colour stays even around each ring.
    """
    height, width = frame_bgr.shape[:2]
    box = clip_box(box, frame_bgr.shape)
    if box is None:
        return None
    x1, y1, x2, y2 = box
    if x2 - x1 < 24 or y2 - y1 < 24:
        return None

    hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
    hue, sat, val = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    red = ((hue <= 12) | (hue >= 170)) & (sat >= 150) & (val >= 40) & (val <= 140)
    value = val.astype(np.float32)

    step, margin = 2, 8
    xs = np.arange(x1 + margin, x2 - margin, step)
    ys = np.arange(y1 + margin, y2 - margin, step)
    if xs.size == 0 or ys.size == 0:
        return None
    grid_x, grid_y = np.meshgrid(xs, ys)
    flat_x = grid_x.ravel()
    flat_y = grid_y.ravel()
    on_red = red[flat_y, flat_x]
    if not np.any(on_red):
        return None
    flat_x = flat_x[on_red]
    flat_y = flat_y[on_red]

    radii = np.arange(10, int(min(x2 - x1, y2 - y1) * 0.46), 3)
    if radii.size < 3:
        return None
    angles = np.linspace(0, 2 * np.pi, 24, endpoint=False)
    sample_x = flat_x[:, None, None] + radii[None, :, None] * np.cos(angles)[None, None, :]
    sample_y = flat_y[:, None, None] + radii[None, :, None] * np.sin(angles)[None, None, :]
    ix = np.clip(np.rint(sample_x).astype(np.int32), 0, width - 1)
    iy = np.clip(np.rint(sample_y).astype(np.int32), 0, height - 1)
    samples = value[iy, ix]

    # A good centre is one where brightness barely changes as you go around a
    # ring (low angular std) but does change as the ring grows (high radial
    # contrast).
    angular_std = samples.std(axis=2).mean(axis=1)
    radial_contrast = samples.mean(axis=2).std(axis=1)
    score = radial_contrast / (angular_std + 1.0)
    winner = int(np.argmax(score))
    if float(score[winner]) < 0.35:
        return None
    cx, cy = float(flat_x[winner]), float(flat_y[winner])
    return int(round(cx)), int(round(cy)), dome_radius(value, cx, cy, box)


def dome_radius(value: np.ndarray, cx: float, cy: float, box: Box) -> int:
    """Outer radius that is still a round ring, before the square corners."""
    x1, y1, x2, y2 = box
    height, width = value.shape
    limit = int(min(cx - x1, x2 - cx, cy - y1, y2 - cy, 70))
    angles = np.linspace(0, 2 * np.pi, 36, endpoint=False)
    radius = 16
    for candidate in range(14, max(16, limit) + 1, 2):
        ix = np.clip(np.rint(cx + candidate * np.cos(angles)).astype(np.int32), 0, width - 1)
        iy = np.clip(np.rint(cy + candidate * np.sin(angles)).astype(np.int32), 0, height - 1)
        if float(value[iy, ix].std()) > 16.0:
            if candidate > 24:
                break
            continue
        radius = candidate
    return radius


def refine_lesion_mask(
    frame_bgr: np.ndarray,
    lesion_mask: np.ndarray,
    box: Box,
) -> np.ndarray:
    """Replace the lesion box fill with the fitted dome disk when one is found.

    Falls back to the incoming box mask, so a failed fit degrades to the
    detector's rectangle rather than dropping the lesion.
    """
    circle = lesion_circle(frame_bgr, box)
    if circle is None:
        return lesion_mask
    cx, cy, radius = circle
    if radius <= 0:
        return lesion_mask
    disk = np.zeros(lesion_mask.shape, dtype=np.uint8)
    cv2.circle(disk, (cx, cy), int(radius), 255, -1, cv2.LINE_AA)
    disk = disk.astype(bool)
    if not np.any(disk):
        return lesion_mask
    # Keep the disk inside the detector's box: the ring search can wander onto a
    # neighbouring structure when the box is loose.
    x1, y1, x2, y2 = box
    inside = np.zeros(lesion_mask.shape, dtype=bool)
    inside[y1 : y2 + 1, x1 : x2 + 1] = True
    return disk & inside


class YoloSegmenter:
    """`predict_all`-compatible wrapper around the trained detector."""

    def __init__(
        self,
        weights: str,
        conf: float = 0.25,
        imgsz: int = 640,
        device: str = "cpu",
    ) -> None:
        self.weights = weights
        self.conf = float(conf)
        self.imgsz = int(imgsz)
        self.device = device
        self.model = load_yolo(weights, device)
        self.names = {int(index): str(name) for index, name in dict(self.model.names).items()}

    def detect_boxes(self, color_bgr: np.ndarray) -> list[tuple[str, float, Box]]:
        result = self.model.predict(
            color_bgr,
            conf=self.conf,
            imgsz=self.imgsz,
            device=self.device,
            verbose=False,
        )[0]
        if result.boxes is None or len(result.boxes) == 0:
            return []
        names = {int(index): str(name) for index, name in dict(result.names).items()}
        boxes: list[tuple[str, float, Box]] = []
        for box in result.boxes:
            label = names.get(int(box.cls.item()), str(int(box.cls.item())))
            xyxy = box.xyxy[0].tolist()
            boxes.append((label, float(box.conf.item()), tuple(int(round(v)) for v in xyxy)))
        return boxes

    def predict_all(self, color_bgr: np.ndarray) -> dict[str, np.ndarray]:
        boxes = self.detect_boxes(color_bgr)
        masks = boxes_to_class_masks(boxes, color_bgr.shape[:2])
        lesion = best_lesion_box(boxes)
        if lesion is not None and "lesion" in masks:
            masks["lesion"] = refine_lesion_mask(color_bgr, masks["lesion"], lesion[1])
        return masks
