"""ArUco target measurements using the shared camera's metric point cloud."""
import math


def detect_marker(image, points, cv2, np, valid=None):
    aruco = getattr(cv2, "aruco", None)
    if aruco is None:
        raise RuntimeError("Follow marker requires OpenCV with the aruco module.")
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    if hasattr(aruco, "ArucoDetector"):
        corners, ids, _ = aruco.ArucoDetector(dictionary).detectMarkers(gray)
    else:
        corners, ids, _ = aruco.detectMarkers(gray, dictionary)
    if ids is None or points is None:
        return None
    for corner, marker_id in zip(corners, ids.flatten()):
        if int(marker_id) != 0:
            continue
        polygon = corner.reshape(4, 2)
        center = polygon.mean(axis=0)
        # Sample inside the target, excluding edges and surrounding background.
        inner = center + (polygon - center) * 0.5
        mask = np.zeros(image.shape[:2], dtype=np.uint8)
        cv2.fillConvexPoly(mask, inner.astype(np.int32), 1)
        selection = mask.astype(bool)
        if valid is not None:
            selection &= np.isfinite(valid) & (valid > 0)
        samples = points[selection]
        samples = samples[np.isfinite(samples).all(axis=1) & (samples[:, 2] > 0)]
        if len(samples) < 12:
            return None
        x, _, z = np.median(samples, axis=0)
        return {"id": 0, "distance_m": float(z),
                "bearing_rad": math.atan2(float(x), float(z)),
                "center_px": [float(v) for v in center]}
    return None


def follow_velocity(marker, clearance, settings, *, moving=False):
    """Conservative forward-only pursuit; positive image bearing turns right."""
    distance = marker["distance_m"]
    bearing = marker["bearing_rad"]
    if not all(math.isfinite(v) for v in (distance, bearing)) or distance <= 0:
        return 0.0, 0.0
    omega = max(-settings["turn_speed_rad_s"],
                min(settings["turn_speed_rad_s"], -bearing * 1.2))
    if abs(bearing) < 0.04:
        omega = 0.0
    error = distance - settings["follow_distance_m"]
    # Stop within 5 cm of the target and resume only beyond 10 cm.
    # This prevents depth noise from repeatedly starting the walking gait.
    threshold = 0.05 if moving else 0.10
    vx = 0.0
    if error > threshold + 1e-6:
        # Avoid tiny creep commands that can produce stepping in place. The
        # shared stream still limits acceleration and respects the speed cap.
        vx = min(settings["forward_speed_m_s"], max(0.06, error * 0.65))
    if (clearance is None or not math.isfinite(clearance)
            or clearance < settings["clearance_m"] or abs(bearing) > 0.25):
        vx = 0.0
    return vx, omega
