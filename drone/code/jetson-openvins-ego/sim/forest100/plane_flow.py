"""仅用于 V2 平地树林的右目深度与光流约束，不访问仿真场景或控制器。

位移预测来自 OpenVINS，姿态增量来自同步陀螺。深度图在右目光轴上
以米表示，零为无效值。所有匹配只使用当前和之前已经送达的观测。
"""

from typing import NamedTuple

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

cv2.setNumThreads(1)


def matrix(rotation):
    # ROS Noetic 的 SciPy 1.3 使用 as_dcm。
    return rotation.as_matrix() if hasattr(rotation, "as_matrix") else rotation.as_dcm()


class Keyframe(NamedTuple):
    stamp: float
    position: np.ndarray
    axes: np.ndarray
    height: float
    image: np.ndarray
    support: np.ndarray


class Registration:
    """在第一帧建立局部坐标系，只更新后续观测的刚体变换。"""

    def __init__(self, intrinsics, step=8):
        fx, fy, cx, cy = intrinsics
        self.step = step
        self.K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]], float)
        self.invK = np.linalg.inv(self.K)
        self.rays = None
        self.noisy = False
        self.R = np.eye(3)
        self.b = np.zeros(3)
        self.axis = self.floor = self.key = None
        self.last = -np.inf
        self.trace = []

    def correct(self, position, axes):
        return self.R @ position + self.b, self.R @ axes

    def cloud(self, depth):
        # 同一平面上逆深度沿像素坐标仿射变化。排除空洞、深度边沿和跨面法线。
        h, w = depth.shape
        if self.rays is None or self.rays.shape[:2] != (h, w):
            v, u = np.mgrid[:h, :w]
            pix = np.stack((u * self.step, v * self.step, np.ones_like(u)), axis=-1)
            self.rays = pix @ self.invK.T
        z = np.where(np.isfinite(depth), depth, 0.0)
        z[(z <= 0.12) | (z > 6.0)] = 0.0
        points = self.rays * z[:, :, None]
        dx = points[1:-1, 2:] - points[1:-1, :-2]
        dy = points[2:, 1:-1] - points[:-2, 1:-1]
        normal = np.cross(dx, dy)
        length = np.linalg.norm(normal, axis=2)
        center = z[1:-1, 1:-1]
        keep = (length > 1.0e-7) & (center > 0)
        # 用纵向相邻三点的共面残差估计深度抖动。按 1 mm 量化保留误差下限。
        a, b = z[:-2, 1:-1], z[2:, 1:-1]
        deviation = abs(2 * a * b / np.maximum(0.0001, a + b) - center)
        valid = keep & (a > 0) & (b > 0)
        jitter = np.median(deviation[valid]) if valid.sum() > 100 else 0.0
        self.noisy = jitter > 0.00055
        gate = min(0.025, 3.5 * jitter) if self.noisy else 0.00105
        for a, b in ((z[1:-1, 2:], z[1:-1, :-2]), (z[2:, 1:-1], z[:-2, 1:-1])):
            keep &= (a > 0) & (b > 0)
            keep &= np.maximum(abs(a - center), abs(b - center)) < 0.035 + 0.05 * center
            keep &= abs(2 * a * b / np.maximum(0.0001, a + b) - center) < gate
        normals = np.zeros_like(points)
        normals[1:-1, 1:-1] = np.where(
            keep[:, :, None], normal / np.maximum(length[:, :, None], 1.0e-10), 0.0
        )
        return points, normals

    @staticmethod
    def level(points):
        """拟合相机下方近似水平的主平面。缺少支撑时不提供高度或倾角。"""
        if len(points) < 60:
            return None
        z0 = np.median(points[:, 2])
        points = points[abs(points[:, 2] - z0) < 0.05]
        if z0 >= 0 or len(points) < 60:
            return None
        x, y, z = points.T
        M = np.column_stack((x, y, np.ones(len(x))))
        H = M.T @ M
        if np.linalg.cond(H) >= 2.0e5:
            return None
        a, b, d = np.linalg.solve(H, M.T @ z)
        if np.hypot(a, b) >= 0.024 or np.std(z - M @ [a, b, d]) >= 0.004:
            return None
        tilt = matrix(Rotation.from_rotvec([-b, a, 0.0]))
        height = -d / np.sqrt(1.0 + a * a + b * b)
        return tilt, height

    def refine_level(self, level, depth, axes):
        # 有抖动时按光轴量测拟合，消除按邻点平滑度筛选平面引起的尺度偏差。
        tilt, height = level
        rays = self.rays @ axes.T
        predicted = -height / np.minimum(-0.02, rays @ tilt[2])
        support = (np.nan_to_num(depth) > 0.12) & (np.abs(depth - predicted) < 0.03)
        if support.sum() < 100:
            return level
        weights = predicted[support] ** 2
        design = rays[support] * weights[:, None]
        values = weights / depth[support]
        gamma, _, rank, _ = np.linalg.lstsq(design, values, rcond=None)
        if rank < 3 or gamma[2] >= 0:
            return level
        height = 1.0 / np.linalg.norm(gamma)
        n = -height * gamma
        if np.linalg.norm(n[:2]) > 0.024:
            return level
        return matrix(Rotation.from_rotvec([n[1], -n[0], 0.0])), height

    def heading(self, walls):
        # 方柱侧面可能相互垂直。四倍角消除正反和直角的歧义。
        # 以首次可靠的观测为参考，不预设方向；无一致方向时沿用陀螺仪。
        if len(walls) < 30:
            return 0.0
        center = np.mean((walls[:, 0] + 1j * walls[:, 1]) ** 4)
        if abs(center) <= 0.997:
            return 0.0
        yaw = np.angle(center) / 4.0
        if self.axis is None:
            self.axis = yaw
        err = np.angle(np.exp(4j * (self.axis - yaw))) / 4.0
        return 0.05 * err if abs(err) < 0.015 else 0.0

    def residual(self, key, p, R, height, image):
        # 用 OpenVINS 预测的相对位姿和深度拟合的平面做逆透视。
        # 两张图处在同一视角后，光流残差反投影为水平位移修正。
        x, A, h0 = key.position, key.axes, key.height
        if min(height, h0) < 0.18 or image.shape != key.image.shape:
            return None, 0
        v, u = np.nonzero(key.support)
        if len(u) < 35:
            return None, 0
        pixels = np.float32(np.column_stack((u, v)) * self.step)
        offset = x - p
        offset[2] = h0 - height
        H = self.K @ R.T @ (np.eye(3) - np.outer(offset, [0.0, 0.0, 1.0]) / h0) @ A @ self.invK
        target = cv2.perspectiveTransform(pixels[None], H)[0]
        col, row = target.T
        use = (col >= 15) & (col < image.shape[1] - 15) & (row >= 15) & (row < image.shape[0] - 15)
        points = pixels[use][::3].copy()
        if len(points) < 18:
            return None, 0
        view = cv2.warpPerspective(
            image, H, image.shape[::-1], flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP
        )
        flow, found, err = cv2.calcOpticalFlowPyrLK(
            key.image,
            view,
            points,
            None,
            winSize=(17, 17),
            maxLevel=1,
            criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 15, 0.004),
        )
        if flow is None:
            return None, 0
        # OpenCV 对匹配失败的点不保证填写残差值。
        valid = found.ravel().astype(bool)
        valid[valid] = err.ravel()[valid] < 12.0

        def ground_xy(uv):
            rays = np.column_stack((uv, np.ones(len(uv)))) @ (A @ self.invK).T
            return -h0 * rays[:, :2] / np.minimum(-0.02, rays[:, 2:])

        d = ground_xy(points[valid]) - ground_xy(flow[valid])
        d = d[np.linalg.norm(d, axis=1) < 0.055]
        if len(d) < 15:
            return None, len(d)
        inliers = np.linalg.norm(d - np.median(d, axis=0), axis=1) < 0.005
        count = int(inliers.sum())
        if count < max(12, 0.45 * len(d)):
            return None, count
        return np.mean(d[inliers], axis=0), count

    def add(self, stamp, position, orientation, depth, image=None):
        if not np.isfinite(stamp) or stamp <= self.last:
            return False
        self.last = stamp
        P, N = self.cloud(depth)
        p, A = self.correct(position, orientation)
        vertical = N @ A[2]
        flat = abs(vertical) > 0.995
        level = self.level(P[flat] @ A.T)
        if self.noisy and level is not None:
            level = self.refine_level(level, depth, A)
        tilt, height = level if level is not None else (np.eye(3), None)
        mask = (abs(vertical) < 0.025) & (np.sum(N * N, axis=2) > 0.9)
        yaw = 0.0 if self.noisy else self.heading(N[mask] @ (tilt @ A).T)
        update = matrix(Rotation.from_rotvec([0.0, 0.0, yaw])) @ tilt
        A = update @ A
        self.R = update @ self.R
        pairs = 0
        used = False
        step = np.zeros(3)
        if height is not None:
            if self.floor is None:
                self.floor = p[2] - height
            if abs(p[2] - height - self.floor) < 0.08:
                step[2] = self.floor + height - p[2]
            if image is not None:
                if self.key is not None and stamp - self.key.stamp <= 0.3:
                    delta, pairs = self.residual(self.key, p, A, height, image)
                    if delta is not None:
                        step[:2] = delta
                        used = True
                support = abs(N @ A[2]) > 0.995
                support[:2, :] = support[-2:, :] = False
                support[:, :2] = support[:, -2:] = False
                self.key = Keyframe(stamp, p + step, A, height, image, support)
        # 每次绕相机中心更新，避免把姿态变化放大为绕世界原点的位置跳变。
        self.b = p + step - self.R @ position
        self.trace.append([stamp, pairs, int(used), *step, yaw, int(height is not None)])
        return used
