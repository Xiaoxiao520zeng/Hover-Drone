#!/usr/bin/env python3
"""把 OpenVINS 相机 IMU 里程计换算到 X25 EVO 外壳几何中心。"""

import numpy as np
import rospy
import tf2_ros
import yaml
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf.transformations import quaternion_from_matrix, quaternion_matrix, quaternion_multiply


def skew(v):
    x, y, z = v
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def transform_covariance(values, jacobian):
    cov = np.asarray(values).reshape(6, 6)
    result = jacobian @ cov @ jacobian.T
    if not np.isfinite(result).all():
        raise ValueError("invalid covariance")
    return result.ravel().tolist()


class CenterTransform:
    def __init__(self, geometry):
        # A 把 IMU 轴转到飞控前左上轴。r 是从 IMU 指向飞控中心的向量，用 IMU 轴表达。
        self.A = np.asarray(geometry["rotation_fc_from_imu"], dtype=float)
        self.r = np.asarray(geometry["fc_center_in_imu_m"], dtype=float)
        imu_in_fc = np.asarray(geometry["imu_in_fc_m"], dtype=float)
        if (self.A.shape != (3, 3) or self.r.shape != (3,) or imu_in_fc.shape != (3,)
                or not np.isfinite(self.r).all() or not np.isfinite(self.A).all()
                or not np.allclose(self.A.T @ self.A, np.eye(3), atol=1e-8, rtol=0)
                or np.linalg.det(self.A) < 0
                or not np.allclose(self.A @ self.r, -imu_in_fc, atol=1e-6, rtol=0)):
            raise ValueError("inconsistent IMU and flight controller geometry")
        transform = np.eye(4)
        transform[:3, :3] = self.A.T
        self.q_imu_fc = quaternion_from_matrix(transform)
        self.offset_jacobian = -skew(self.r)
        self.twist_jacobian = np.zeros((6, 6))
        self.twist_jacobian[:3, :3] = self.twist_jacobian[3:, 3:] = self.A
        self.twist_jacobian[:3, 3:] = self.A @ self.offset_jacobian

    def static_transform(self):
        tf = TransformStamped()
        tf.header.stamp = rospy.Time.now()
        tf.header.frame_id, tf.child_frame_id = "imu", "fc_center"
        t, q = tf.transform.translation, tf.transform.rotation
        t.x, t.y, t.z = self.r
        q.x, q.y, q.z, q.w = self.q_imu_fc
        return tf

    def convert(self, msg):
        if (msg.header.frame_id, msg.child_frame_id) != ("global", "imu"):
            raise ValueError("expected global -> imu odometry")
        pose, twist = msg.pose.pose, msg.twist.twist
        p, q, v, w = pose.position, pose.orientation, twist.linear, twist.angular
        qi = np.array([q.x, q.y, q.z, q.w])
        position = np.array([p.x, p.y, p.z])
        velocity = np.array([v.x, v.y, v.z, w.x, w.y, w.z])
        norm = np.linalg.norm(qi)
        if (not np.isfinite(norm) or norm < 1e-6 or not np.isfinite(position).all()
                or not np.isfinite(velocity).all()):
            raise ValueError("invalid pose or twist")
        qi = qi / norm
        R = quaternion_matrix(qi)[:3, :3]
        result = Odometry()
        result.header.stamp = msg.header.stamp
        result.header.frame_id, result.child_frame_id = "global", "fc_center"
        p, q = result.pose.pose.position, result.pose.pose.orientation
        p.x, p.y, p.z = position + R @ self.r
        q.x, q.y, q.z, q.w = quaternion_multiply(qi, self.q_imu_fc)
        # v_fc = A (v_imu + ω_imu × r)，发布局部速度，只由 EGO 转一次 global。
        v, w = result.twist.twist.linear, result.twist.twist.angular
        v.x, v.y, v.z, w.x, w.y, w.z = self.twist_jacobian @ velocity
        # OpenVINS 的位置误差在 global，姿态小量沿 IMU 轴。传播到新点的固定轴位姿误差。
        J = np.eye(6)
        J[:3, 3:] = R @ self.offset_jacobian
        J[3:, 3:] = R
        result.pose.covariance = transform_covariance(msg.pose.covariance, J)
        result.twist.covariance = transform_covariance(msg.twist.covariance, self.twist_jacobian)
        return result


def main():
    rospy.init_node("fc_center_odom")
    with open(rospy.get_param("~geometry_file"), encoding="utf-8") as fp:
        center = CenterTransform(yaml.safe_load(fp)["nominal_geometry"])
    broadcaster = tf2_ros.StaticTransformBroadcaster()
    broadcaster.sendTransform(center.static_transform())
    publisher = rospy.Publisher("~output", Odometry, queue_size=10)

    def on_odom(msg):
        try:
            publisher.publish(center.convert(msg))
        except ValueError as error:
            rospy.logwarn_throttle(1.0, "Skipping invalid OpenVINS sample: %s", error)

    rospy.Subscriber("~input", Odometry, on_odom, queue_size=10, tcp_nodelay=True)
    rospy.spin()


if __name__ == "__main__":
    main()
