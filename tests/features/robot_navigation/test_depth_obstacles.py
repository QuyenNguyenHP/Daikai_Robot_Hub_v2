"""D415 floor calibration, obstacle memory and detours on synthetic depth images."""
import math
import unittest

import numpy as np

from backend.features.robot_navigation import depth_obstacles as depth
from backend.features.robot_navigation import detour

WIDTH, HEIGHT = 424, 240
K = [[307.0, 0, 212.0], [0, 307.0, 120.0], [0, 0, 1]]


def render(boxes=(), height=1.3, pitch=30.0, roll=0.0, forward=0.0, noise=0.0, wall=None):
    """Depth image of a floor with boxes (x0, x1, y0, y1, top) in base_link."""
    p, r = math.radians(pitch), math.radians(roll)
    ahead = np.array([math.cos(p), 0, -math.sin(p)])
    right = np.array([0, -1.0, 0])
    down = np.cross(ahead, right)
    right, down = right * math.cos(r) + down * math.sin(r), down * math.cos(r) - right * math.sin(r)
    v, u = np.mgrid[0:HEIGHT, 0:WIDTH]
    rays = (((u - K[0][2]) / K[0][0])[..., None] * right + ((v - K[1][2]) / K[1][1])[..., None] * down + ahead)
    origin = np.array([forward, 0, height])
    with np.errstate(divide='ignore', invalid='ignore'):
        z = np.where(rays[..., 2] < -1e-6, -height / rays[..., 2], np.inf)
        solids = [(b[0], b[1], b[2], b[3], 0.0, b[4]) for b in boxes]
        if wall:
            solids.append((wall, wall + 0.2, -5, 5, 0.0, 3.0))
        for x0, x1, y0, y1, z0, z1 in solids:
            t0 = (np.array([x0, y0, z0]) - origin) / rays
            t1 = (np.array([x1, y1, z1]) - origin) / rays
            near = np.nanmax(np.minimum(t0, t1), axis=2)
            far = np.nanmin(np.maximum(t0, t1), axis=2)
            z = np.where((near <= far) & (near > 0), np.minimum(z, near), z)
    if noise:
        z = z + np.random.default_rng(1).normal(0, noise, z.shape) * np.where(np.isfinite(z), z, 0) ** 2
    return np.where(np.isfinite(z) & (z < 10), z, 0.0).astype(np.float32)


def mount(**camera):
    return depth.calibrate(depth.camera_points(render(noise=0.002, **camera), K)[0])[0]


def seen(image, mounted):
    points, _ = depth.camera_points(image, K)
    normal, height, _ = depth.corrected(points, mounted)
    base = depth.to_base(points, normal, height, mounted['forward'])
    obstacle, floor = depth.classify(base)
    return base[obstacle, :2], base[floor, :2]


class CalibrationTests(unittest.TestCase):
    def test_height_pitch_and_roll_are_measured_from_the_floor(self):
        for pitch, roll, height in ((30, 0, 1.3), (45, 4, 1.25), (20, -3, 1.4)):
            result = mount(pitch=pitch, roll=roll, height=height)
            shown = depth.describe(result, K, HEIGHT)
            self.assertAlmostEqual(shown['height_m'], height, delta=0.03)
            self.assertAlmostEqual(shown['pitch_deg'], pitch, delta=1.0)
            self.assertAlmostEqual(abs(shown['roll_deg']), abs(roll), delta=1.0)

    def test_reports_where_the_floor_becomes_visible(self):
        steep, flat = (depth.describe(mount(pitch=p), K, HEIGHT) for p in (35, 10))
        self.assertLess(steep['floor_visible_from_m'], 1.1)
        self.assertGreater(flat['floor_visible_from_m'], 2.0)

    def test_wall_only_or_empty_picture_is_refused(self):
        with self.assertRaises(depth.CalibrationError):
            depth.calibrate(depth.camera_points(render(pitch=0, wall=0.8), K)[0])
        with self.assertRaises(depth.CalibrationError):
            depth.calibrate(np.empty((0, 3)))

    def test_table_in_front_is_not_taken_as_the_floor(self):
        image = render(boxes=[(0.6, 1.8, -1.5, 1.5, 0.7)], pitch=35)
        with self.assertRaises(depth.CalibrationError):
            depth.calibrate(depth.camera_points(image, K)[0])

    def test_mount_validation(self):
        good = mount()
        self.assertIsNotNone(depth.validate_mount(good))
        for bad in (None, {}, dict(good, height=9), dict(good, normal=[0, 0, 0]), dict(good, forward=2)):
            self.assertIsNone(depth.validate_mount(bad))


class FloorAheadTests(unittest.TestCase):
    LANE = {'half_width': 0.30, 'edge': 0.35, 'front': 0.2, 'stop': 0.7}

    def share(self, image, mounted):
        nearest = depth.describe(mounted, K, HEIGHT)['floor_visible_from_m']
        return depth.floor_share(seen(image, mounted)[1], nearest, self.LANE)

    def test_clear_floor_is_seen_at_both_camera_tilts(self):
        for camera in ({'pitch': 45, 'height': 1.16}, {'pitch': 30}):
            self.assertGreater(self.share(render(noise=0.003, **camera), mount(**camera)), 0.95)

    def test_no_depth_or_a_hole_in_the_lane_is_not_free_floor(self):
        camera = {'pitch': 45, 'height': 1.16}
        image, mounted = render(noise=0.003, **camera), mount(**camera)
        self.assertEqual(self.share(np.zeros_like(image), mounted), 0.0)
        half = image.copy()
        half[:, WIDTH // 2:] = 0                 # shiny floor on the right
        self.assertLess(self.share(half, mounted), depth.MIN_FLOOR_SHARE)
        self.assertLess(self.share(np.where(image > 0, image * 1.15, 0), mounted), depth.MIN_FLOOR_SHARE)
        self.assertEqual(depth.floor_share(np.empty((0, 2)), None, self.LANE), 0.0)


class ObstacleTests(unittest.TestCase):
    def test_clear_noisy_floor_has_no_obstacle_cells(self):
        obstacle, floor = seen(render(noise=0.004), mount())
        self.assertEqual(len(depth.cells(obstacle, depth.CELL_POINTS)), 0)
        self.assertGreater(len(floor), 1000)

    def test_low_box_is_found_at_the_right_place(self):
        obstacle, _ = seen(render(boxes=[(1.5, 1.8, 0.1, 0.5, 0.25)], noise=0.002), mount())
        found = (depth.cells(obstacle, depth.CELL_POINTS) + 0.5) * depth.CELL_M
        self.assertGreater(len(found), 5)
        self.assertTrue((np.abs(found[:, 0] - 1.65) < 0.25).all())
        self.assertTrue((found[:, 1] > 0).all() and (found[:, 1] < 0.6).all())

    def test_leaning_robot_does_not_turn_the_floor_into_obstacles(self):
        calibrated = mount(pitch=30)
        for lean in (-4, 4):
            obstacle, _ = seen(render(pitch=30 + lean, noise=0.002), calibrated)
            self.assertEqual(len(depth.cells(obstacle, depth.CELL_POINTS)), 0, lean)

    def test_leaning_robot_still_sees_a_low_box(self):
        obstacle, _ = seen(render(boxes=[(1.4, 1.7, -0.2, 0.2, 0.25)], pitch=33), mount(pitch=30))
        self.assertGreater(len(depth.cells(obstacle, depth.CELL_POINTS)), 3)

    def test_large_flat_obstacle_is_not_absorbed_as_floor(self):
        obstacle, _ = seen(render(boxes=[(1.2, 2.5, -1.5, 1.5, 0.2)]), mount())
        self.assertGreater(len(depth.cells(obstacle, depth.CELL_POINTS)), 100)

    def test_covered_camera_has_a_low_valid_ratio(self):
        self.assertLess(depth.camera_points(np.zeros((HEIGHT, WIDTH), np.float32), K)[1], depth.MIN_VALID_RATIO)
        self.assertGreater(depth.camera_points(render(), K)[1], 0.5)

    def test_forward_offset_moves_the_obstacle_away_from_the_robot(self):
        image = render(boxes=[(1.5, 1.8, -0.2, 0.2, 0.3)])
        near, far = (np.median(seen(image, dict(mount(), forward=f))[0][:, 0]) for f in (0.0, 0.1))
        self.assertAlmostEqual(far - near, 0.1, delta=0.03)


class MemoryTests(unittest.TestCase):
    BOX = np.array([[1.0 + i * 0.01, j * 0.01] for i in range(10) for j in range(10)])

    def test_obstacle_below_the_picture_is_remembered_while_approaching(self):
        memory = depth.ObstacleMemory()
        memory.update(self.BOX, np.empty((0, 2)), (0, 0, 0), 0.0)
        # 0.6 m further on the camera sees only floor beyond the box.
        memory.update(np.empty((0, 2)), self.BOX + [1.5, 0], (0.6, 0, 0), 1.0)
        points = memory.points((0.6, 0, 0))
        self.assertAlmostEqual(points[:, 0].min(), 0.4, delta=0.06)
        scan = depth.virtual_scan(points)
        self.assertAlmostEqual(scan[depth.SCAN_BINS // 2], 0.42, delta=0.06)
        self.assertTrue(np.isinf(scan[0]))

    def test_seeing_the_floor_again_frees_the_cell(self):
        memory = depth.ObstacleMemory()
        memory.update(self.BOX, np.empty((0, 2)), (0, 0, 0), 0.0)
        memory.update(np.empty((0, 2)), self.BOX, (0, 0, 0), 1.0)
        self.assertEqual(len(memory.points((0, 0, 0))), 0)

    def test_old_cells_expire(self):
        memory = depth.ObstacleMemory()
        nothing = np.empty((0, 2))
        memory.update(self.BOX, nothing, (0, 0, 0), 0.0)
        # Close to the robot a low obstacle is below the picture: kept longer.
        near = (float(self.BOX[:, 0].min()) - 0.4, 0, 0)
        memory.update(nothing, nothing, near, depth.MEMORY_S + 1)
        self.assertGreater(len(memory.points(near)), 0)
        memory.update(nothing, nothing, near, depth.NEAR_MEMORY_S + 1)
        self.assertEqual(len(memory.points(near)), 0)
        memory.update(self.BOX + [1.5, 0], nothing, (0, 0, 0), 40.0)
        memory.update(nothing, nothing, (0, 0, 0), 40.0 + depth.MEMORY_S + 1)
        self.assertEqual(len(memory.points((0, 0, 0))), 0)

    def test_fast_turn_does_not_smear_the_memory(self):
        memory = depth.ObstacleMemory()
        for i in range(20):
            memory.update(self.BOX, np.empty((0, 2)), (0, 0, -0.1 * i), 0.1 * i)
        once = len(depth.cells(self.BOX, depth.CELL_POINTS))
        self.assertLessEqual(len(memory.points((0, 0, 0), 9)), once)
        memory.update(self.BOX, np.empty((0, 2)), (0, 0, -1.92), 2.0)      # slow again
        self.assertGreater(len(memory.points((0, 0, 0), 9)), once)

    def test_only_the_lane_ahead_is_marked_as_stopping(self):
        base = np.array([[0.6, 0.0, 0.5], [0.6, 0.5, 0.5], [0.7, 0.1, 0.0], [1.5, 0.1, 0.0], [1.5, -0.6, 0.0]])
        obstacle, floor = base[:, 2] > 0.1, base[:, 2] == 0
        marks = depth.lane_marks(base, obstacle, floor, {'front': 0.2, 'half_width': 0.30, 'edge': 0.35, 'stop': 0.7})
        self.assertEqual({k: np.nonzero(v)[0].tolist() for k, v in marks.items()},
                         {'ahead': [0], 'edge': [], 'beside': [1], 'free': [2, 3], 'stop': [2]})

    def test_scan_bearing_is_counter_clockwise_from_forward(self):
        scan = depth.virtual_scan([[0.0, 1.0]])
        self.assertEqual(int(np.median(np.nonzero(np.isfinite(scan)))), depth.SCAN_BINS * 3 // 4)

    def test_transform_round_trip(self):
        pose = (1.0, -2.0, 0.7)
        np.testing.assert_allclose(depth.inverse(depth.transform([[1, 2]], pose), pose), [[1, 2]])


class DetourTests(unittest.TestCase):
    PATH = [[i * 0.05, 0.0, 0.0] for i in range(121)]       # 6 m straight ahead
    DRAWN = [False] * 121

    def test_clear_or_far_obstacle_keeps_the_path(self):
        self.assertIsNone(detour.check(self.PATH, self.DRAWN, (0, 0), []))
        self.assertIsNone(detour.check(self.PATH, self.DRAWN, (0, 0), [[2.0, 0.6]]))
        self.assertIsNone(detour.check(self.PATH, self.DRAWN, (0, 0), [[4.0, 0.0]]))
        self.assertIsNone(detour.check(self.PATH, self.DRAWN, (3, 0), [[1.0, 0.0]]))   # already passed

    def test_joins_the_path_behind_the_obstacle(self):
        index = detour.check(self.PATH, self.DRAWN, (0, 0), [[2.0, 0.0], [2.4, 0.1]])
        self.assertAlmostEqual(self.PATH[index][0], 2.4 + 0.45 + 0.5, delta=0.12)

    def test_obstacle_on_the_end_has_no_detour(self):
        self.assertEqual(detour.check(self.PATH, self.DRAWN, (4.5, 0), [[5.9, 0.0]]), 'end')

    def test_detour_is_kept_while_the_body_fits(self):
        planned = [True] * 121
        self.assertIsNone(detour.check(self.PATH, planned, (0, 0), [[2.0, 0.38]]))
        self.assertIsNotNone(detour.check(self.PATH, planned, (0, 0), [[2.0, 0.30]]))

    def test_splice_keeps_the_rest_of_the_drawn_path(self):
        way = [[0, 0], [1, 0.8], [2, 0.8], [3, 0.0]]
        poses, planned = detour.splice(self.PATH, self.DRAWN, 60, way)
        self.assertEqual(poses[4:], self.PATH[60:])
        self.assertEqual(planned[:5], [True] * 4 + [False])
        with self.assertRaises(ValueError):
            detour.splice(self.PATH, self.DRAWN, 60, [[0, 0]])
        with self.assertRaises(ValueError):
            detour.splice(self.PATH, self.DRAWN, 60, [[0, 0], [1, 1]])

    def test_known_walls_are_not_unexpected(self):
        occupied = np.zeros((40, 40), dtype=bool)
        occupied[:, 30] = True                              # wall at x = 1.5
        left = detour.unexpected([[1.4, 1.0], [0.5, 1.0], [9.0, 9.0]], occupied, 0.05, (0.0, 0.0))
        self.assertEqual(left.tolist(), [[0.5, 1.0], [9.0, 9.0]])


if __name__ == '__main__':
    unittest.main()
