"""不需要 ROS 的局部几何与失效回退测试。"""

import unittest

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from plane_flow import Registration, matrix

INTRINSICS = [400.0, 400.0, 319.5, 199.5]
CAMERA = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
ORIGIN = np.array([0.0, 0.0, 1.0])


def floor_frame(axes=CAMERA, height=1.0):
    v, u = np.mgrid[0:400:8, 0:640:8]
    rays = np.stack(((u - 319.5) / 400.0, (v - 199.5) / 400.0, np.ones_like(u)), axis=-1)
    depth = -height / np.minimum(rays @ axes[2], -1.0e-6)
    return np.rint(np.where(depth < 6.0, depth, 0.0) * 1000.0) * 0.001


class PlaneFlowTest(unittest.TestCase):
    def setUp(self):
        self.reg = Registration(INTRINSICS)

    def test_gravity_and_range(self):
        tilt = matrix(Rotation.from_rotvec([0.04, -0.05, 0.02]))
        axes = tilt @ CAMERA
        points, normals = self.reg.cloud(floor_frame(axes, 1.13))
        valid = abs(normals @ axes[2]) > 0.995
        rotation, height = self.reg.level(points[valid] @ axes.T)
        self.assertLess(np.linalg.norm(rotation - np.eye(3)), 0.0003)
        self.assertAlmostEqual(height, 1.13, delta=0.0003)

    def test_flow_undoes_local_prediction_error_even_away_from_origin(self):
        # 对静止纹理故意预测相机移动，校正量方向应相反。
        rng = np.random.RandomState(1)
        image = cv2.GaussianBlur(rng.randint(0, 255, (400, 640), dtype=np.uint8), (5, 5), 1.0)
        p = np.array([57.0, 8.0, 1.0])
        B = matrix(Rotation.from_rotvec([0.0, 0.0, 0.74])) @ CAMERA
        prediction = p + [0.006, -0.005, 0.013]
        self.reg.add(0.0, p, B, floor_frame(B), image)
        self.assertTrue(self.reg.add(0.1, prediction, B, floor_frame(B), image))
        corrected, axes = self.reg.correct(prediction, B)
        self.assertLess(np.linalg.norm(corrected - p), 0.001)
        self.assertLess(np.linalg.norm(axes - B), 0.0003)

    def test_rejected_or_missing_depth_keeps_increment(self):
        self.reg.add(1.0, ORIGIN, CAMERA, floor_frame())
        self.reg.add(1.1, ORIGIN + [0.0, 0.0, 0.01], CAMERA, floor_frame())
        before = self.reg.correct(ORIGIN, CAMERA)
        for k, bad in enumerate((0.0, np.nan, np.inf, -1.0, 22.0)):
            self.assertFalse(self.reg.add(1.2 + k * 0.1, ORIGIN, CAMERA, np.full((50, 80), bad)))
        after = self.reg.correct(ORIGIN + [0.5, 0.0, 0.0], CAMERA)
        self.assertTrue(np.allclose(before[1], after[1]))
        self.assertAlmostEqual(np.linalg.norm(after[0] - before[0]), 0.5, places=8)
        count = len(self.reg.trace)
        for stamp in (1.0, 1.2, np.nan):
            self.assertFalse(self.reg.add(stamp, ORIGIN, CAMERA, floor_frame()))
        self.assertEqual(len(self.reg.trace), count)

    def test_noisy_optical_depth(self):
        rng = np.random.RandomState(711)
        A = matrix(Rotation.from_rotvec([0.04, -0.02, -0.1])) @ CAMERA
        depth = floor_frame(A)
        z = np.where(depth > 0, depth + rng.normal(0, 0.005, depth.shape), 0.0)
        self.reg.add(0.0, ORIGIN, A, z)
        self.assertTrue(self.reg.noisy)
        self.assertIsNone(self.reg.axis)
        self.assertIsNotNone(self.reg.floor)
        self.assertAlmostEqual(self.reg.floor, 0.0, delta=0.005)
        self.assertLess(np.linalg.norm(self.reg.R - np.eye(3)), 0.003)

    def test_no_forced_world_heading(self):
        def walls(angle):
            a = angle + np.arange(80) * np.pi / 2
            return np.column_stack((np.cos(a), np.sin(a), np.zeros_like(a)))

        self.assertEqual(self.reg.heading(walls(0.6)), 0.0)
        self.assertAlmostEqual(self.reg.heading(walls(0.604)), -0.0002, places=8)
        self.assertEqual(self.reg.heading(walls(1.0)), 0.0)
        self.assertEqual(self.reg.heading(walls(0.6)[:2]), 0.0)
        self.assertEqual(self.reg.heading(np.vstack((walls(0.6), walls(0.2)))), 0.0)

    def test_textureless_or_stale_frame(self):
        blank = np.zeros((400, 640), np.uint8)
        self.reg.add(1.0, ORIGIN, CAMERA, floor_frame(), blank)
        self.assertFalse(self.reg.add(1.1, ORIGIN, CAMERA, floor_frame(), blank))
        self.assertFalse(self.reg.add(2.0, ORIGIN, CAMERA, floor_frame(), blank))
        self.assertEqual(self.reg.trace[-1][1], 0)


if __name__ == "__main__":
    unittest.main()
