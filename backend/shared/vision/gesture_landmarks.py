"""Supplement the canned gesture labels using hand landmarks."""
import math


def index_points_down(landmarks, width, height):
    """Check for a straight, downward index and three folded fingers."""
    if len(landmarks) != 21:
        return False
    points = [(point['x'] * width, point['y'] * height) for point in landmarks]

    def distance(first, second):
        x, y = points[first]
        other_x, other_y = points[second]
        return math.hypot(x - other_x, y - other_y)

    palm_width = distance(5, 17)
    index_length = sum(distance(joint, joint + 1) for joint in (5, 6, 7))
    if palm_width <= 0 or index_length <= 0 or distance(5, 8) < 0.9 * index_length:
        return False
    # Image y increases downward. Use pixel coordinates for the direction
    # check so the camera's aspect ratio does not bias the result.
    down = points[8][1] - points[5][1]
    if down < max(0.55 * palm_width, 0.85 * distance(5, 8)):
        return False
    return all(distance(0, tip) < distance(0, tip - 2) for tip in (12, 16, 20))
