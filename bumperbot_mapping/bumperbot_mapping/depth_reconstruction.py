#!/usr/bin/env python3
"""
Builds a 3D map by stitching together the stereo camera's point clouds.

Subscribes: /point_cloud   (with "rgb" or "intensity")
Publishes:  /merged_cloud  (the 3D map so far)
            /octomap       (only if the octomap Python package is installed)

Parameters:
    global_frame  (str)    frame the map is built in, default "odom"
    resolution    (float)  cube size in meters, default 0.05
    min_depth     (float)  nearest distance to keep in meters, default 0.1
    max_depth     (float)  farthest distance to keep in meters, default 5.0
    max_rate      (float)  most clouds to add per second, default 2.0
"""
import time

import numpy as np

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time

from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2

from tf2_ros import Buffer, TransformListener, TransformException

# The 3D map works without octomap; only the /octomap topic needs it
try:
    import octomap
    from octomap_msgs.msg import Octomap
except ImportError:
    octomap = None


class DepthReconstruction(Node):

    def __init__(self, name):
        super().__init__(name)
        self.global_frame_ = self.declare_parameter("global_frame", "odom").value
        self.resolution_ = self.declare_parameter("resolution", 0.05).value
        self.min_depth_ = self.declare_parameter("min_depth", 0.1).value
        self.max_depth_ = self.declare_parameter("max_depth", 5.0).value
        self.min_period_ = 1.0 / self.declare_parameter("max_rate", 2.0).value
        self.last_time_ = 0.0

        self.tf_buffer_ = Buffer()
        self.tf_listener_ = TransformListener(self.tf_buffer_, self)

        # The global map: Nx3 points + Nx3 colors accumulated over time
        self.merged_points_ = np.empty((0, 3))
        self.merged_colors_ = np.empty((0, 3))

        # Best effort works with any publisher. Depth 1 means we always get the
        # newest cloud instead of working through a backlog of old ones.
        cloud_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT)
        # Own callback group, so TF keeps updating while a cloud is processed
        self.cloud_sub_ = self.create_subscription(
            PointCloud2, "point_cloud", self.cloud_callback, cloud_qos,
            callback_group=MutuallyExclusiveCallbackGroup())
        self.merged_cloud_pub_ = self.create_publisher(
            PointCloud2, "merged_cloud", 1)

        if octomap is not None:
            self.octree_ = octomap.OcTree(self.resolution_)
            self.octomap_pub_ = self.create_publisher(Octomap, "octomap", 1)
        else:
            self.octree_ = None
            self.get_logger().info(
                "octomap Python package not found: publishing /merged_cloud only")

        self.get_logger().info("Waiting for point clouds")

    def cloud_callback(self, cloud_msg):
        # Skip clouds that arrive faster than max_rate
        now = time.monotonic()
        if now - self.last_time_ < self.min_period_:
            return
        self.last_time_ = now

        # Use color if the cloud has it, otherwise brightness
        names = [field.name for field in cloud_msg.fields]
        if "rgb" in names:
            extra = "rgb"
        elif "intensity" in names:
            extra = "intensity"
        else:
            self.get_logger().warn(
                f"Cloud has no rgb or intensity field: {names}",
                throttle_duration_sec=5.0)
            return

        cloud = point_cloud2.read_points(
            cloud_msg, field_names=("x", "y", "z", extra), skip_nans=True)

        # Drop points that are too close or too far (z points out of the camera)
        cloud = cloud[(cloud["z"] >= self.min_depth_) & (cloud["z"] <= self.max_depth_)]
        if cloud.shape[0] == 0:
            return

        points = np.column_stack((cloud["x"], cloud["y"], cloud["z"])).astype(np.float64)
        if extra == "rgb":
            colors = self.unpack_rgb(cloud["rgb"])
        else:
            gray = np.clip(cloud["intensity"], 0.0, 1.0) * 255.0
            colors = np.column_stack((gray, gray, gray))

        # Where was the camera when this cloud was taken?
        try:
            transform = self.tf_buffer_.lookup_transform(
                self.global_frame_, cloud_msg.header.frame_id,
                Time.from_msg(cloud_msg.header.stamp),
                timeout=Duration(seconds=0.2))
        except TransformException as error:
            self.get_logger().warn(
                f"Skipping cloud, no transform: {error}", throttle_duration_sec=5.0)
            return

        # Move the points from the camera frame to the global frame
        t = transform.transform.translation
        q = transform.transform.rotation
        rotation = self.quaternion_to_matrix(q.x, q.y, q.z, q.w)
        points = points @ rotation.T + np.array([t.x, t.y, t.z])

        # Thin out the new cloud first, then merge it into the map
        points, colors = self.voxel_grid_filter(points, colors, self.resolution_)
        self.merged_points_, self.merged_colors_ = self.voxel_grid_filter(
            np.vstack((self.merged_points_, points)),
            np.vstack((self.merged_colors_, colors)),
            self.resolution_)

        self.merged_cloud_pub_.publish(
            self.to_point_cloud2(self.merged_points_, self.merged_colors_))

        if self.octree_ is not None:
            self.publish_octomap(points)

    def publish_octomap(self, new_points):
        # Only the new points are added; the octree remembers the rest
        for point in new_points:
            self.octree_.updateNode(point, True, lazy_eval=True)
        self.octree_.updateInnerOccupancy()

        msg = Octomap()
        msg.header.frame_id = self.global_frame_
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.binary = True
        msg.id = "OcTree"
        msg.resolution = self.resolution_
        # writeBinary() returns a text header ending in "data", then the raw
        # bytes that the Octomap message expects
        serialized = self.octree_.writeBinary()
        marker = b"\ndata\n"
        payload = serialized[serialized.find(marker) + len(marker):]
        msg.data = np.frombuffer(payload, dtype=np.int8).tolist()
        self.octomap_pub_.publish(msg)

    @staticmethod
    def quaternion_to_matrix(x, y, z, w):
        return np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ])

    @staticmethod
    def voxel_grid_filter(points, colors, leaf_size):
        # Find which cube each point is in, counting from the lowest corner
        cubes = np.floor(points / leaf_size).astype(np.int64)
        cubes -= cubes.min(axis=0)

        # Give every cube a single number, which is much faster to group by
        size = cubes.max(axis=0) + 1
        cube_ids = (cubes[:, 0] * size[1] + cubes[:, 1]) * size[2] + cubes[:, 2]
        _, group, counts = np.unique(
            cube_ids, return_inverse=True, return_counts=True)

        # Replace each group with its average position and color
        def average(data):
            return np.column_stack([
                np.bincount(group, weights=data[:, i]) / counts
                for i in range(data.shape[1])])

        return average(points), average(colors)

    @staticmethod
    def unpack_rgb(rgb):
        # The float32 "rgb" field really holds the bits 0x00RRGGBB
        bits = np.ascontiguousarray(rgb, dtype=np.float32).view(np.uint32)
        return np.column_stack(
            ((bits >> 16) & 0xFF, (bits >> 8) & 0xFF, bits & 0xFF)).astype(np.float64)

    def to_point_cloud2(self, points, colors):
        # Pack the r, g, b channels back into a single float32 field
        channels = np.rint(colors).astype(np.uint32)
        bits = (channels[:, 0] << 16) | (channels[:, 1] << 8) | channels[:, 2]

        cloud = np.empty(points.shape[0], dtype=[
            ("x", np.float32), ("y", np.float32),
            ("z", np.float32), ("rgb", np.float32)])
        cloud["x"] = points[:, 0]
        cloud["y"] = points[:, 1]
        cloud["z"] = points[:, 2]
        cloud["rgb"] = bits.view(np.float32)

        msg = PointCloud2()
        msg.header.frame_id = self.global_frame_
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.height = 1
        msg.width = cloud.shape[0]
        msg.fields = [
            PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
            for i, name in enumerate(("x", "y", "z", "rgb"))]
        msg.is_bigendian = False
        msg.point_step = cloud.dtype.itemsize
        msg.row_step = msg.point_step * cloud.shape[0]
        msg.is_dense = True
        msg.data = cloud.tobytes()
        return msg


def main():
    rclpy.init()
    node = DepthReconstruction("depth_reconstruction")
    # Two threads: one for the clouds, one for TF
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()