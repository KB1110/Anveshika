#!/usr/bin/env python3
"""
Adds BNO055-like orientation error to the simulated body IMU.

Gazebo adds noise to acceleration and angular velocity but always reports a
perfect orientation. This node perturbs the orientation with an error that
drifts slowly (first-order Gauss-Markov), as a fusion filter's error does,
and fills in the covariances.
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu


class OrientationError:
    """Roll, pitch and heading error [rad], each Gauss-Markov with a fixed std dev."""

    def __init__(self, stddev, correlation_time, rng):
        self.stddev = np.asarray(stddev, dtype=float)
        self.correlation_time = correlation_time
        self.rng = rng
        self.reset()

    def reset(self):
        self.value = self.rng.normal(0.0, self.stddev)
        return self.value

    def step(self, dt):
        decay = math.exp(-dt / self.correlation_time)
        self.value = decay * self.value + self.rng.normal(
            0.0, self.stddev * math.sqrt(1.0 - decay * decay))
        return self.value


def quaternion_multiply(a, b):
    """Hamilton product of two (w, x, y, z) quaternions."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ])


def apply_error(q, error, lsb):
    """Rotate q by a small rotation vector about the fixed axes, then quantize."""
    angle = float(np.linalg.norm(error))
    if angle > 0.0:
        delta = np.concatenate(([math.cos(angle / 2)], math.sin(angle / 2) * error / angle))
        q = quaternion_multiply(delta, q)
    if lsb > 0.0:
        q = np.round(q / lsb) * lsb
    return q / np.linalg.norm(q)


def diagonal(stddev):
    return [float(v) for v in np.diag(np.square(stddev)).ravel()]


class ImuOrientationNoise(Node):

    def __init__(self):
        super().__init__('imu_orientation_noise')
        heading = self.declare_parameter('heading_stddev_deg', 2.5).value
        tilt = self.declare_parameter('tilt_stddev_deg', 0.5).value
        correlation_time = self.declare_parameter('correlation_time', 60.0).value
        self.lsb = self.declare_parameter('quaternion_lsb', 2.0 ** -14).value
        accel = self.declare_parameter('accel_stddev', 0.0116).value
        gyro = self.declare_parameter('gyro_stddev', 0.00138).value
        seed = self.declare_parameter('seed', -1).value  # negative: different every run
        if correlation_time <= 0.0:
            raise ValueError('correlation_time must be positive')

        stddev = np.radians([tilt, tilt, heading])
        self.error = OrientationError(
            stddev, correlation_time, np.random.default_rng(seed if seed >= 0 else None))
        self.orientation_covariance = diagonal(stddev)
        self.gyro_covariance = diagonal([gyro] * 3)
        self.accel_covariance = diagonal([accel] * 3)
        self.last_stamp = None

        self.publisher = self.create_publisher(Imu, 'imu', 50)
        self.create_subscription(Imu, 'imu/sim_raw', self.callback, 50)

    def callback(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_stamp is not None:
            dt = stamp - self.last_stamp
            if dt >= 0.0:
                self.error.step(dt)
            else:  # simulation was reset
                self.error.reset()
        self.last_stamp = stamp

        o = msg.orientation
        q = apply_error(np.array([o.w, o.x, o.y, o.z]), self.error.value, self.lsb)
        o.w, o.x, o.y, o.z = (float(v) for v in q)
        msg.orientation_covariance = self.orientation_covariance
        msg.angular_velocity_covariance = self.gyro_covariance
        msg.linear_acceleration_covariance = self.accel_covariance
        self.publisher.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(ImuOrientationNoise())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
