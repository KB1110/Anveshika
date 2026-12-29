"""Drives the rover from cmd_vel and publishes wheel odometry."""
import math

from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from tf2_ros import TransformBroadcaster

from anveshika_drive.kinematics import (
    ACKERMANN, DIFFERENTIAL, DriveKinematics, integrate, MODES, STOPPED, WHEELS, wrap)

STEER_JOINTS = (
    'left_bogie_front_left_motor_mount_joint',
    'left_bogie_back_left_motor_mount_joint',
    'right_bogie_front_right_motor_mount_joint',
    'right_bogie_back_right_motor_mount_joint',
)
DRIVE_JOINTS = tuple(f'{wheel}_wheel_joint' for wheel in WHEELS)
MAX_MISALIGNMENT = 0.35  # [rad], wheels do not roll beyond this
MIN_SKID_TURN = 0.05  # [rad/s], in differential mode the wheels slip when turning faster


class DriveNode(Node):

    def __init__(self):
        super().__init__('drive')
        self.requested_mode = self.declare_parameter('mode', ACKERMANN).value
        if self.requested_mode not in MODES:
            raise ValueError(f'mode must be one of {MODES}')
        self.radius = self.declare_parameter('wheel_radius', 0.10).value
        self.max_wheel_speed = self.declare_parameter('max_wheel_speed', 0.5).value
        self.linear_accel = self.declare_parameter('max_linear_accel', 1.0).value
        self.angular_accel = self.declare_parameter('max_angular_accel', 3.0).value
        self.timeout = self.declare_parameter('cmd_vel_timeout', 0.5).value
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        publish_tf = self.declare_parameter('publish_tf', True).value
        self.kinematics = DriveKinematics(
            self.declare_parameter('wheelbase', 0.50).value,
            self.declare_parameter('track', 0.37).value,
            math.radians(self.declare_parameter('max_ackermann_steer', 45.0).value),
            self.declare_parameter('skid_factor', 1.0).value)

        self.mode = self.requested_mode
        self.spin = False
        self.command = np.zeros(3)
        self.command_time = None
        self.twist = np.zeros(3)
        self.steer_target = np.zeros(4)
        self.pose = np.zeros(3)

        # Measured. Joint state stamps are also this node's clock: Gazebo's /clock
        # runs at 1 kHz, which is expensive to follow in Python
        self.steer = None
        self.rolled = None
        self.time = None

        self.steer_publishers = [
            self.create_publisher(Float64, f'drive/{w}/steer', 10) for w in WHEELS]
        self.speed_publishers = [
            self.create_publisher(Float64, f'drive/{w}/speed', 10) for w in WHEELS]
        self.odom_publisher = self.create_publisher(Odometry, 'odom', 10)
        self.mode_publisher = self.create_publisher(
            String, 'drive_mode/active',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.mode_publisher.publish(String(data=self.mode))
        self.tf_broadcaster = TransformBroadcaster(self) if publish_tf else None
        self.create_subscription(Twist, 'cmd_vel', self.on_command, 10)
        self.create_subscription(String, 'drive_mode', self.on_mode, 10)
        self.create_subscription(JointState, 'joint_states', self.on_joints, 10)

    def on_mode(self, msg):
        if msg.data in MODES:
            self.requested_mode = msg.data
        else:
            self.get_logger().warning(f'Unknown drive mode "{msg.data}", use one of {MODES}')

    def on_command(self, msg):
        command = np.array([msg.linear.x, msg.linear.y, msg.angular.z])
        if not np.isfinite(command).all():
            self.get_logger().warning('Ignoring cmd_vel that is not finite')
            return
        self.command = command
        self.command_time = self.time

    def on_joints(self, msg):
        joints = dict(zip(msg.name, msg.position))
        try:
            steer = np.array([joints[name] for name in STEER_JOINTS])
            rolled = np.array([joints[name] for name in DRIVE_JOINTS])
        except KeyError:
            return  # a message about other joints
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        if self.time is None or now < self.time:  # first message, or simulation was reset
            self.pose = np.zeros(3)
            self.twist = np.zeros(3)
            self.command_time = None
        elif now == self.time:
            return
        else:
            dt = now - self.time
            distances = wrap(rolled - self.rolled) * self.radius
            motion = self.kinematics.body_motion(self.mode, (steer + self.steer) / 2, distances)
            self.pose = integrate(self.pose, motion)
            self.publish_odometry(msg.header.stamp, motion / dt)
        previous = self.time
        self.steer, self.rolled, self.time = steer, rolled, now
        if previous is not None and now > previous:
            self.control(min(now - previous, 0.1))

    def control(self, dt):
        target = self.choose_target()
        misaligned = np.abs(self.steer_target - self.steer).max()
        # Hold the wheels back until they point the right way, to avoid scrubbing
        readiness = max(0.0, 1.0 - misaligned / MAX_MISALIGNMENT)
        moving = np.abs(self.twist).max() >= STOPPED
        if readiness > 0.0 or not moving or not target.any():
            change = target - self.twist
            linear = np.linalg.norm(change[:2])
            if linear > self.linear_accel * dt:
                change[:2] *= self.linear_accel * dt / linear
            change[2] = np.clip(change[2], -self.angular_accel * dt, self.angular_accel * dt)
            self.twist = self.kinematics.shape(self.mode, self.spin, self.twist + change)

        self.steer_target, speeds = self.kinematics.wheel_commands(
            self.mode, self.twist, self.steer_target)
        for i in range(4):
            self.steer_publishers[i].publish(Float64(data=float(self.steer_target[i])))
            self.speed_publishers[i].publish(
                Float64(data=float(readiness * speeds[i] / self.radius)))

    def choose_target(self):
        """Return the twist to head for, stopping first if the wheels must be rearranged."""
        stop = np.zeros(3)
        stopped = np.abs(self.twist).max() < STOPPED
        if self.requested_mode != self.mode:
            if not stopped:
                return stop
            self.mode = self.requested_mode
            self.spin = False
            self.mode_publisher.publish(String(data=self.mode))
            self.get_logger().info(f'Drive mode: {self.mode}')

        if self.command_time is None or self.time - self.command_time > self.timeout:
            return stop
        spin = self.kinematics.is_spin(self.mode, self.command)
        if spin != self.spin:
            if not stopped:
                return stop
            self.spin = spin
        target = self.kinematics.shape(self.mode, self.spin, self.command)
        return self.kinematics.limit(self.mode, target, self.max_wheel_speed)

    def publish_odometry(self, stamp, velocity):
        x, y, yaw = (float(v) for v in self.pose)
        qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = float(velocity[0])
        odom.twist.twist.linear.y = float(velocity[1])
        odom.twist.twist.angular.z = float(velocity[2])
        # Wheels say nothing about z, roll and pitch, so mark those as unknown
        odom.pose.covariance = np.diag([0.01, 0.01, 1e6, 1e6, 1e6, 0.02]).ravel().tolist()
        skidding = self.mode == DIFFERENTIAL and abs(velocity[2]) > MIN_SKID_TURN
        linear, angular = (0.04, 0.25) if skidding else (4e-4, 2.5e-3)
        odom.twist.covariance = np.diag(
            [linear, linear, 1e6, 1e6, 1e6, angular]).ravel().tolist()
        self.odom_publisher.publish(odom)

        if self.tf_broadcaster is not None:
            transform = TransformStamped()
            transform.header = odom.header
            transform.child_frame_id = self.base_frame
            transform.transform.translation.x = x
            transform.transform.translation.y = y
            transform.transform.rotation.z = qz
            transform.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(transform)


def main():
    rclpy.init()
    try:
        rclpy.spin(DriveNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
