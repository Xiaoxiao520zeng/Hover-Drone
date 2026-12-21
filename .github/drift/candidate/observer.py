"""V2 forest-only inertial frame stabilisation and depth registration.

Inputs: OpenVINS odometry, the same OAK IMU, and optical-Z depth. No mission,
scene, simulator, navigation feedback or external position data is used.
"""

import os
import threading
from collections import deque
from pathlib import Path

import numpy as np
import rospy
import tf2_ros
import yaml
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image, Imu

from plane_flow import Registration, matrix

from_matrix = Rotation.from_matrix if hasattr(Rotation, "from_matrix") else Rotation.from_dcm


def vector(v):
    return np.array([v.x, v.y, v.z])


class Observer:
    def __init__(self):
        geometry = yaml.safe_load(Path("config/airframe_geometry.yaml").read_text())["nominal_geometry"]
        chain = Path("config/openvins/kalibr_imucam_chain.yaml").read_text()
        right = yaml.safe_load("".join(chain.splitlines(True)[1:]))["cam1"]
        self.F = np.asarray(geometry["rotation_fc_from_imu"], float)
        self.offset = np.asarray(geometry["imu_in_fc_m"], float)
        camera = np.asarray(right["T_imu_cam"], float)
        self.arm = self.offset + self.F @ camera[:3, 3]
        self.optical = self.F @ camera[:3, :3]
        self.reg = Registration(right["intrinsics"])
        self.lock = threading.RLock()
        self.gyro = {}
        self.previous = None
        self.last = None
        self.history = deque(maxlen=180)
        self.images = deque(maxlen=8)
        self.right = {}
        self.queue = deque(maxlen=20)
        self.raw = []
        self.tf = tf2_ros.TransformBroadcaster()
        if not np.allclose(self.F @ self.F.T, np.eye(3), atol=1.0e-6) or np.linalg.det(self.F) < 0:
            raise ValueError("invalid IMU mounting rotation")
        self.pub = rospy.Publisher("/forest/odomimu", Odometry, queue_size=30, tcp_nodelay=True)
        self.subs = [
            rospy.Subscriber("/oak/imu/data", Imu, self.on_imu, queue_size=500, tcp_nodelay=True),
            rospy.Subscriber(
                "/oak/right/image_rect", Image, self.on_right, queue_size=10, buff_size=4 * 1024 * 1024
            ),
            rospy.Subscriber(
                "/oak/stereo/image_raw", Image, self.on_depth, queue_size=8, buff_size=8 * 1024 * 1024
            ),
            rospy.Subscriber(
                "/ov_msckf/odomimu", Odometry, self.on_odom, queue_size=50, tcp_nodelay=True
            ),
        ]
        rospy.on_shutdown(self.save)

    def save(self):
        with self.lock:
            out = Path(os.environ["SIMDIR"])
            np.savetxt(
                out / "registration.csv",
                self.reg.trace,
                delimiter=",",
                header="stamp,pairs,accepted,dx,dy,dz,dyaw,level",
            )
            np.savetxt(
                out / "openvins_fc.csv", self.raw, delimiter=",", header="stamp,x,y,z,qx,qy,qz,qw"
            )
            print("FUSION", len(self.raw), "odom", len(self.reg.trace), "range")

    def on_imu(self, msg):
        k = msg.header.stamp.to_nsec()
        w = self.F @ vector(msg.angular_velocity)
        with self.lock:
            if self.previous is None:
                # V2 starts on level ground. The starting body heading defines +X.
                R = np.eye(3)
            else:
                t0, w0, R = self.previous
                dt = (k - t0) * 1.0e-9
                if dt <= 0:
                    return
                if dt > 0.06:
                    rospy.logerr("missing gyro samples, %.4f s", dt)
                    rospy.signal_shutdown("missing gyro samples")
                    return
                R = R @ matrix(Rotation.from_rotvec(0.5 * (w0 + w) * dt))
            self.previous = k, w, R
            # The 100 Hz simulator averages over the 10 ms ending at this stamp.
            # Advance the half-window with the latest available measured rate.
            self.gyro[k] = R @ matrix(Rotation.from_rotvec(0.005 * w))
            if len(self.gyro) > 400:
                del self.gyro[next(iter(self.gyro))]
            self.publish_ready()

    def on_right(self, msg):
        if msg.encoding != "mono8" or msg.header.frame_id != "oak_right_camera_optical_frame":
            return
        frame = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, : msg.width]
        with self.lock:
            self.right[msg.header.stamp.to_nsec()] = frame
            if len(self.right) > 20:
                del self.right[next(iter(self.right))]

    def on_depth(self, msg):
        if msg.encoding != "16UC1" or msg.header.frame_id != "oak_right_camera_optical_frame":
            return
        depth = np.frombuffer(msg.data, dtype=">u2" if msg.is_bigendian else "<u2")
        img = depth.reshape(msg.height, msg.step // 2)[::8, : msg.width : 8].astype(float) * 0.001
        with self.lock:
            self.images.append((msg.header.stamp.to_nsec(), img))

    def on_odom(self, msg):
        if (msg.header.frame_id, msg.child_frame_id) != ("global", "imu"):
            return
        with self.lock:
            self.queue.append(msg)
            self.publish_ready()

    def publish_ready(self):
        while self.queue and self.previous is not None:
            k = self.queue[0].header.stamp.to_nsec()
            # OpenVINS publishes on the current IMU stamp. Accommodate ROS time rounding.
            if k > self.previous[0] + 2:
                break
            msg = self.queue.popleft()
            B = self.gyro.get(k)
            if B is None:
                for shift in [-1, 1, -2, 2]:
                    if k + shift in self.gyro:
                        B = self.gyro[k + shift]
                        break
            if B is None:
                rospy.logerr_throttle(2.0, "VIO stamp %.9f missing from IMU history", k * 1e-9)
                continue
            self.process(msg, k, B)

    def register(self, k):
        # A frame cannot affect any odometry already published.
        while self.images and self.images[0][0] <= k:
            if self.images[0][0] not in self.right and k - self.images[0][0] < 40000000:
                break
            t, img = self.images.popleft()
            photo = self.right.pop(t, None)
            while len(self.history) >= 2 and self.history[1][0] <= t:
                self.history.popleft()
            if not self.history or self.history[0][0] > t:
                continue
            t0, p, A = self.history[0]
            if t > t0:
                t1, p1, A1 = self.history[1]
                f = (t - t0) / (t1 - t0)
                p = p + f * (p1 - p)
                A = A @ matrix(Rotation.from_rotvec(f * from_matrix(A.T @ A1).as_rotvec()))
            self.reg.add(t * 1e-9, p + A @ self.arm, A @ self.optical, img, photo)

    def process(self, msg, k, B):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        Q = np.array([q.x, q.y, q.z, q.w])
        A = matrix(Rotation.from_quat(Q)) @ self.F.T
        fc = vector(p) - A @ self.offset
        D = B @ A.T
        if self.last is None:
            x = fc.copy()
        else:
            t0, prev, D0, x0 = self.last
            if k <= t0:
                return
            x = x0 + 0.5 * (D + D0) @ (fc - prev)
        self.last = k, fc, D, x
        self.history.append((k, x, B))
        self.raw.append([k * 1e-9, *fc, *from_matrix(A).as_quat()])
        self.register(k)
        pos, axes = self.reg.correct(x + B @ self.offset, B @ self.F)
        p.x, p.y, p.z = pos
        q.x, q.y, q.z, q.w = from_matrix(axes).as_quat()
        # Rotate global position covariance. IMU-frame errors and child twists
        # retain their basis. This is not a calibrated posterior covariance.
        J = np.eye(6)
        J[:3, :3] = self.reg.R @ D
        C = np.array(msg.pose.covariance).reshape(6, 6)
        msg.pose.covariance = (J @ C @ J.T).ravel().tolist()
        tf = TransformStamped()
        tf.header = msg.header
        tf.child_frame_id = msg.child_frame_id
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = pos
        tf.transform.rotation = q
        self.tf.sendTransform(tf)
        self.pub.publish(msg)


if __name__ == "__main__":
    rospy.init_node("forest_observer")
    if not rospy.get_param("/use_sim_time", False):
        raise RuntimeError("simulation only")
    observer = Observer()
    rospy.spin()
