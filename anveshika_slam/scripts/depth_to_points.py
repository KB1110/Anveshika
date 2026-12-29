#!/usr/bin/env python3
"""
Turn depth images into small, clean point clouds for 3D SLAM.

Each block of pixels becomes one point at the block's median depth, which averages
out most of the sensor noise. Blocks that straddle an edge are dropped.

depth/points_ordered has the same points for the terrain detector, which also needs to know
where the camera saw nothing: it keeps the image's rows and columns.
"""
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField


def block_depths(depth, block, max_spread):
    """Median depth of each block x block square; NaN where unusable."""
    rows, columns = depth.shape[0] // block, depth.shape[1] // block
    blocks = depth[:rows * block, :columns * block].reshape(rows, block, columns, block)
    blocks = np.sort(blocks.transpose(0, 2, 1, 3).reshape(rows, columns, -1), axis=-1)
    count = blocks.shape[-1]
    middle = blocks[..., count // 2].copy()
    # Invalid pixels are infinite and sort last, so they fail this test too
    with np.errstate(invalid='ignore'):
        usable = blocks[..., 3 * count // 4] - blocks[..., count // 4] < max_spread
    middle[~usable] = np.nan
    return middle


def back_project(depths, block, fx, fy, cx, cy):
    """Points (x right, y down, z forward) for an array of block depths."""
    rows, columns = np.indices(depths.shape)
    u = (columns + 0.5) * block - 0.5
    v = (rows + 0.5) * block - 0.5
    return np.stack([(u - cx) / fx * depths, (v - cy) / fy * depths, depths], axis=-1)


def make_cloud(header, points, names):
    """Return a PointCloud2 from an array of (rows, columns, len(names)) values."""
    cloud = PointCloud2()
    cloud.header = header
    cloud.height, cloud.width = points.shape[:2]
    cloud.fields = [
        PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
        for i, name in enumerate(names)]
    cloud.point_step = 4 * len(names)
    cloud.row_step = cloud.point_step * cloud.width
    cloud.is_dense = bool(np.isfinite(points).all())
    cloud.data = points.astype(np.float32).tobytes()
    return cloud


class DepthToPoints(Node):

    def __init__(self):
        super().__init__('depth_to_points')
        self.block = self.declare_parameter('block_size', 8).value
        self.min_depth = self.declare_parameter('min_depth', 0.3).value
        self.max_depth = self.declare_parameter('max_depth', 5.0).value
        self.max_spread = self.declare_parameter('max_spread', 0.3).value
        self.period = 1.0 / self.declare_parameter('rate', 10.0).value
        self.info = None
        self.last = None
        self.publisher = self.create_publisher(PointCloud2, 'depth/points', 10)
        self.ordered_publisher = self.create_publisher(PointCloud2, 'depth/points_ordered', 2)
        self.create_subscription(
            CameraInfo, 'camera_info', self.on_info, qos_profile_sensor_data)
        # Reliable: images are sent in many pieces, and losing one piece loses the image
        self.create_subscription(Image, 'depth_image', self.on_image, 2)

    def on_info(self, msg):
        self.info = msg

    def on_image(self, msg):
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.info is None:
            return
        # Allow half a frame of slack so 30 Hz input gives an even 10 Hz
        if self.last is not None and 0.0 <= now - self.last < self.period - 0.017:
            return
        self.last = now

        if msg.encoding == '32FC1':
            depth = np.frombuffer(msg.data, np.float32).reshape(msg.height, -1)
        elif msg.encoding in ('16UC1', 'mono16'):  # millimetres, from the real camera
            depth = np.frombuffer(msg.data, np.uint16).reshape(msg.height, -1) * np.float32(1e-3)
        else:
            self.get_logger().error(f'Unsupported depth encoding {msg.encoding}', once=True)
            return
        depth = np.where(
            np.isfinite(depth) & (depth > self.min_depth), depth, np.inf)[:, :msg.width]
        depths = block_depths(depth, self.block, self.max_spread)
        k = self.info.k
        calibration = self.block, k[0], k[4], k[2], k[5]
        points = back_project(depths, *calibration).reshape(-1, 3)
        with np.errstate(invalid='ignore'):
            points = points[points[:, 2] < self.max_depth]
        self.publisher.publish(make_cloud(msg.header, points[None], 'xyz'))

        if self.ordered_publisher.get_subscription_count():
            # Rays that reach nothing in range end at max_depth, with hit = 0
            hit = depths < self.max_depth
            depths = np.where(depths >= self.max_depth, self.max_depth, depths)
            points = back_project(depths, *calibration)
            self.ordered_publisher.publish(make_cloud(
                msg.header, np.dstack([points, hit]), ('x', 'y', 'z', 'hit')))


def main():
    rclpy.init()
    try:
        rclpy.spin(DepthToPoints())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
