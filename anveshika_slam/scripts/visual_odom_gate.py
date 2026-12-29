#!/usr/bin/env python3
"""
Drop visual odometry that claims the rover moved faster than it can.

Tracking sometimes jumps, for example while climbing out of a ditch. The odometry filter
can reject outliers too, but only compared with its own estimate: once a jump has got in,
it would reject the correct measurements that follow.
"""
import math

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class VisualOdomGate(Node):

    def __init__(self):
        super().__init__('visual_odom_gate')
        self.max_speed = self.declare_parameter('max_speed', 0.7).value
        self.publisher = self.create_publisher(Odometry, 'visual_odom', 10)
        self.create_subscription(Odometry, 'visual_odom/raw', self.on_odom, 10)

    def on_odom(self, msg):
        v = msg.twist.twist.linear
        speed = math.sqrt(v.x ** 2 + v.y ** 2 + v.z ** 2)
        if speed <= self.max_speed:  # also false for NaN
            self.publisher.publish(msg)
        else:
            self.get_logger().info(
                f'Ignoring a jump in visual odometry ({speed:.1f} m/s)',
                throttle_duration_sec=5.0)


def main():
    rclpy.init()
    try:
        rclpy.spin(VisualOdomGate())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
