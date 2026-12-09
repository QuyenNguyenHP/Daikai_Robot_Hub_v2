"""Compose the image shown in the XR headset from several robot cameras.

side_by_side: head camera (left) and gripper/wrist camera (right), same size, centred on a dark
canvas. The canvas keeps a 4:3 aspect so the pair sits in the middle of the operator's view
instead of spreading into the peripheral vision.
"""
import cv2
import numpy as np

TILE_H, TILE_W = 480, 640
GAP = 20
CANVAS_W = 2 * TILE_W + GAP                 # 1300
CANVAS_H = int(round(CANVAS_W * 3 / 4 / 2)) * 2   # 976, 4:3 and even
SIDE_BY_SIDE_SHAPE = [CANVAS_H, CANVAS_W]   # [height, width] for TeleVuerWrapper img_shape


def _tile(img, label):
    if img is None:
        tile = np.full((TILE_H, TILE_W, 3), 40, np.uint8)
        cv2.putText(tile, "no signal", (TILE_W // 2 - 90, TILE_H // 2), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 0, 255), 2)
    elif img.shape[:2] != (TILE_H, TILE_W):
        # fit inside the tile keeping the aspect ratio (e.g. R1 head camera 544x448)
        scale = min(TILE_W / img.shape[1], TILE_H / img.shape[0])
        w, h = int(round(img.shape[1] * scale)), int(round(img.shape[0] * scale))
        tile = np.zeros((TILE_H, TILE_W, 3), np.uint8)
        y, x = (TILE_H - h) // 2, (TILE_W - w) // 2
        tile[y:y + h, x:x + w] = cv2.resize(img, (w, h), interpolation=cv2.INTER_AREA if scale < 1 else cv2.INTER_LINEAR)
    else:
        tile = img.copy()
    cv2.putText(tile, label, (12, 34), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 0), 4)
    cv2.putText(tile, label, (12, 34), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2)
    return tile


def compose_side_by_side(head_bgr, wrist_bgr, head_label="HEAD D415", wrist_label="GRIPPER"):
    canvas = np.zeros((CANVAS_H, CANVAS_W, 3), np.uint8)
    y = (CANVAS_H - TILE_H) // 2
    canvas[y:y + TILE_H, 0:TILE_W] = _tile(head_bgr, head_label)
    canvas[y:y + TILE_H, TILE_W + GAP:CANVAS_W] = _tile(wrist_bgr, wrist_label)
    return canvas
