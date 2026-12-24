"""Metric stereo depth measurements. Load native libraries only when used."""
from __future__ import annotations

import typing as _typing38
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    import numpy as np

# Nearest reliable obstacle calculation. The region is split into local cells;
# cells with too little valid stereo depth are ignored as likely noise.
CENTER_CLEARANCE_CELL_SIZE_PX = 16
CENTER_CLEARANCE_MIN_VALID_RATIO = 0.40


def _object_distance(
    points_3d: np.ndarray,
    disparity: np.ndarray,
    box: _typing38.Tuple[int, int, int, int],
    inner_scale: float,
    min_distance_m: float,
    max_distance_m: float,
    mode: str,
) -> _typing38.Union[float, None]:
    """Use the robust inner-box median calculation from the reference script."""
    import numpy as np

    x1, y1, x2, y2 = box
    center_x = (x1 + x2) / 2.0
    center_y = (y1 + y2) / 2.0
    half_width = max(2.0, (x2 - x1) * inner_scale / 2.0)
    half_height = max(2.0, (y2 - y1) * inner_scale / 2.0)
    inner_x1 = max(0, int(center_x - half_width))
    inner_y1 = max(0, int(center_y - half_height))
    inner_x2 = min(points_3d.shape[1], int(center_x + half_width) + 1)
    inner_y2 = min(points_3d.shape[0], int(center_y + half_height) + 1)

    roi_points = points_3d[inner_y1:inner_y2, inner_x1:inner_x2]
    roi_disparity = disparity[inner_y1:inner_y2, inner_x1:inner_x2]
    distances = (
        np.linalg.norm(roi_points, axis=2)
        if mode == "euclidean"
        else roi_points[:, :, 2]
    )
    valid = (
        np.isfinite(distances)
        & (roi_disparity > 0.5)
        & (distances >= min_distance_m)
        & (distances <= max_distance_m)
    )
    samples = distances[valid]
    if samples.size < 20:
        return None
    low, high = np.percentile(samples, (10, 90))
    trimmed = samples[(samples >= low) & (samples <= high)]
    return float(np.median(trimmed)) if trimmed.size >= 10 else None


def _depth_heatmap(
    points_3d: np.ndarray,
    disparity: np.ndarray,
    min_distance_m: float,
    max_distance_m: float,
) -> np.ndarray:
    """Create a metric Z-depth heatmap where red is near and blue is far."""
    import numpy as np
    import cv2

    depth = points_3d[:, :, 2]
    valid = (
        np.isfinite(depth)
        & (disparity > 0.5)
        & (depth >= min_distance_m)
        & (depth <= max_distance_m)
    )
    normalized = np.zeros(depth.shape, dtype=np.float32)
    normalized[valid] = 1.0 - (
        (depth[valid] - min_distance_m) / (max_distance_m - min_distance_m)
    )
    preview = cv2.applyColorMap(
        np.clip(normalized * 255.0, 0, 255).astype(np.uint8), cv2.COLORMAP_TURBO
    )
    preview[~valid] = (20, 20, 20)
    cv2.putText(
        preview,
        f"Depth: red=near ({min_distance_m:.2f}m), blue=far ({max_distance_m:.0f}m)",
        (10, 22),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.45,
        (255, 255, 255),
        1,
        cv2.LINE_AA,
    )
    return preview


def _region_distance(
    points_3d: np.ndarray,
    disparity: np.ndarray,
    region: _typing38.Tuple[float, float, float, float],
    min_distance_m: float,
    max_distance_m: float,
    mode: str,
    percentile: float = 10.0,
    cell_size_px: int = CENTER_CLEARANCE_CELL_SIZE_PX,
    min_valid_ratio: float = CENTER_CLEARANCE_MIN_VALID_RATIO,
) -> _typing38.Union[float, None]:
    """Return the nearest reliable local surface in the image region."""
    import numpy as np

    height, width = disparity.shape[:2]
    x1 = max(0, min(width - 1, int(width * region[0])))
    y1 = max(0, min(height - 1, int(height * region[1])))
    x2 = max(x1 + 1, min(width, int(width * region[2])))
    y2 = max(y1 + 1, min(height, int(height * region[3])))
    roi_points = points_3d[y1:y2, x1:x2]
    roi_disparity = disparity[y1:y2, x1:x2]
    distances = (
        np.linalg.norm(roi_points, axis=2)
        if mode == "euclidean"
        else roi_points[:, :, 2]
    )
    valid = (
        np.isfinite(distances)
        & (roi_disparity > 0.5)
        & (distances >= min_distance_m)
        & (distances <= max_distance_m)
    )
    samples = distances[valid]
    if samples.size < 100:
        return None

    # A raw minimum is easily corrupted by one mismatched stereo pixel. Use
    # the nearest median from a sufficiently populated local cell instead.
    cell_distances = []
    roi_height, roi_width = distances.shape
    for cell_y in range(0, roi_height, cell_size_px):
        for cell_x in range(0, roi_width, cell_size_px):
            cell_y2 = min(roi_height, cell_y + cell_size_px)
            cell_x2 = min(roi_width, cell_x + cell_size_px)
            cell_valid = valid[cell_y:cell_y2, cell_x:cell_x2]
            if (
                cell_valid.size == 0
                or np.count_nonzero(cell_valid) < cell_valid.size * min_valid_ratio
            ):
                continue
            cell_values = distances[cell_y:cell_y2, cell_x:cell_x2][cell_valid]
            cell_distances.append(float(np.median(cell_values)))

    if cell_distances:
        return min(cell_distances)
    return float(np.percentile(samples, percentile))
