"""Marks steep slopes and ditches from the depth camera, in the SLAM map."""
from collections import deque

from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import Buffer, TransformException, TransformListener

from anveshika_terrain.terrain_grid import NO_GO, TerrainGrid

MAX_WAIT = 1.0  # [s], for the pose that belongs to an image
STANDING_RADIUS = 0.35  # [m], the ground under the rover


def matrix(transform):
    """Rotation matrix and translation of a TransformStamped."""
    q, t = transform.transform.rotation, transform.transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    rotation = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return rotation, np.array([t.x, t.y, t.z])


def colours(cost):
    """Return packed colours: green (easy) through yellow to red, and purple for no-go."""
    part = np.clip(cost / 99.0, 0.0, 1.0)
    red = (np.minimum(2 * part, 1.0) * 255).astype(np.uint32)
    green = (np.minimum(2 - 2 * part, 1.0) * 200).astype(np.uint32)
    packed = red << 16 | green << 8
    packed[cost == NO_GO] = 0xC000FF
    return packed


class TerrainNode(Node):

    def __init__(self):
        super().__init__('terrain')
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.grid = TerrainGrid(**{
            name: self.declare_parameter(name, default).value
            for name, default in (
                ('size', 20.0), ('resolution', 0.1), ('free_slope', 20.0), ('max_slope', 40.0),
                ('slope_radius', 0.2), ('min_drop', 0.1), ('wall_distance', 1.0),
                ('hidden_cost', 80))})
        x, y = STANDING_RADIUS * np.mgrid[-1:1:15j, -1:1:15j]
        self.standing = np.stack([x, y, 0 * x], axis=-1)[np.hypot(x, y) < STANDING_RADIUS]
        self.waiting = deque(maxlen=20)
        self.skipped = 0
        self.stamp = None
        self.published = None

        self.tf = Buffer(cache_time=Duration(seconds=5))
        self.tf_listener = TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cost_publisher = self.create_publisher(OccupancyGrid, 'terrain/cost', latched)
        self.cloud_publisher = self.create_publisher(PointCloud2, 'terrain/cloud', latched)
        self.create_subscription(PointCloud2, 'depth/points_ordered', self.on_cloud, 5)
        self.create_timer(0.05, self.add_images)
        self.create_timer(1.0 / self.declare_parameter('publish_rate', 2.0).value, self.publish)

    def on_cloud(self, cloud):
        self.waiting.append(cloud)

    def add_images(self):
        """Add the images whose pose is known by now. SLAM publishes it a little later."""
        while self.waiting:
            cloud = self.waiting[0]
            stamp = Time.from_msg(cloud.header.stamp)
            try:
                camera = self.tf.lookup_transform(self.map_frame, cloud.header.frame_id, stamp)
                base = self.tf.lookup_transform(self.map_frame, self.base_frame, stamp)
            except TransformException as error:
                newest = Time.from_msg(self.waiting[-1].header.stamp)
                if newest - stamp < Duration(seconds=MAX_WAIT):
                    return
                self.skipped += 1
                if self.skipped >= 10:  # a few are normal while SLAM starts
                    self.get_logger().warning(
                        f'No pose for the depth images: {error}', throttle_duration_sec=5.0)
                self.waiting.popleft()
                continue
            self.waiting.popleft()
            self.skipped = 0
            self.add_image(cloud, matrix(camera), matrix(base))

    def add_image(self, cloud, camera, base):
        data = np.frombuffer(cloud.data, np.float32).reshape(cloud.height, cloud.width, 4)
        rotation, position = camera
        self.grid.move_to(*base[1][:2])
        self.grid.add_standing_ground(self.standing @ base[0].T + base[1])
        self.grid.add_image(
            data[..., :3].astype(float) @ rotation.T + position, data[..., 3] > 0.5, position)
        self.stamp = cloud.header.stamp

    def publish(self):
        if self.stamp == self.published:
            return
        self.published = self.stamp
        cost = self.grid.cost()
        msg = OccupancyGrid()
        msg.header.stamp = self.stamp
        msg.header.frame_id = self.map_frame
        msg.info.map_load_time = self.stamp
        msg.info.resolution = self.grid.resolution
        msg.info.width = msg.info.height = self.grid.cells
        msg.info.origin.position.x, msg.info.origin.position.y = map(float, self.grid.origin)
        msg.info.origin.orientation.w = 1.0
        msg.data.frombytes(cost.tobytes())
        self.cost_publisher.publish(msg)
        if self.cloud_publisher.get_subscription_count():
            self.cloud_publisher.publish(self.cloud(msg.header, cost))

    def cloud(self, header, cost):
        """Show the cost on the ground's surface, for RViz."""
        rows, columns = np.nonzero(cost >= 0)
        points = np.zeros(len(rows), [
            ('x', np.float32), ('y', np.float32), ('z', np.float32), ('rgb', np.uint32)])
        points['x'], points['y'] = (
            (np.stack([columns, rows]) + 0.5) * self.grid.resolution + self.grid.origin[:, None])
        height = self.grid.height[rows, columns]
        points['z'] = np.where(np.isnan(height), self.grid.ray[rows, columns], height)
        points['rgb'] = colours(cost[rows, columns])
        cloud = PointCloud2()
        cloud.header = header
        cloud.height, cloud.width = 1, len(points)
        cloud.fields = [
            PointField(name=name, offset=4 * i, datatype=kind, count=1)
            for i, (name, kind) in enumerate((
                ('x', PointField.FLOAT32), ('y', PointField.FLOAT32),
                ('z', PointField.FLOAT32), ('rgb', PointField.UINT32)))]
        cloud.point_step = 16
        cloud.row_step = 16 * len(points)
        cloud.is_dense = True
        cloud.data = points.tobytes()
        return cloud


def main():
    rclpy.init()
    try:
        rclpy.spin(TerrainNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
