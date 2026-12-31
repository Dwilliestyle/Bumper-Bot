#!/usr/bin/env python3
"""
Filters and thins out a point cloud.

Subscribes: /point_cloud     (from stereo_vision.py)
Publishes:  /filtered_cloud  (one averaged point per small cube of space)

Works with clouds that carry "intensity" (stereo_vision.py) or "rgb" (color).

Parameters:
    input_topic  (str)    default "point_cloud"
    leaf_size    (float)  cube size in meters, default 0.05
    min_depth    (float)  nearest distance to keep in meters, default 0.1
    max_depth    (float)  farthest distance to keep in meters, default 5.0
"""
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2


class PointCloudProcessing(Node):

    def __init__(self, name):
        super().__init__(name)
        input_topic = self.declare_parameter("input_topic", "point_cloud").value
        self.leaf_size_ = self.declare_parameter("leaf_size", 0.05).value
        self.min_depth_ = self.declare_parameter("min_depth", 0.1).value
        self.max_depth_ = self.declare_parameter("max_depth", 5.0).value

        # Best effort input, to match stereo_vision.py
        self.cloud_sub_ = self.create_subscription(
            PointCloud2, input_topic, self.cloud_callback, qos_profile_sensor_data)
        # Reliable output, so RViz works with its default settings
        self.filtered_cloud_pub_ = self.create_publisher(
            PointCloud2, "filtered_cloud", 10)

        self.get_logger().info(f"Filtering {input_topic} into filtered_cloud")

    def cloud_callback(self, cloud_msg):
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

        points = np.column_stack((cloud["x"], cloud["y"], cloud["z"]))
        if extra == "rgb":
            values = self.unpack_rgb(cloud["rgb"])
        else:
            values = cloud["intensity"].reshape(-1, 1)

        points, values = self.voxel_grid_filter(points, values, self.leaf_size_)

        if extra == "rgb":
            values = self.pack_rgb(values)

        fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name=extra, offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        filtered = np.column_stack((points, values)).astype(np.float32)
        # Keep the original header, so the time and frame still match the image
        self.filtered_cloud_pub_.publish(
            point_cloud2.create_cloud(cloud_msg.header, fields, filtered))

    @staticmethod
    def voxel_grid_filter(points, values, leaf_size):
        # Find which cube each point is in, counting from the lowest corner
        cubes = np.floor(points / leaf_size).astype(np.int64)
        cubes -= cubes.min(axis=0)

        # Give every cube a single number, which is much faster to group by
        size = cubes.max(axis=0) + 1
        cube_ids = (cubes[:, 0] * size[1] + cubes[:, 1]) * size[2] + cubes[:, 2]
        _, group, counts = np.unique(
            cube_ids, return_inverse=True, return_counts=True)

        # Replace each group with its average position and color/brightness
        def average(data):
            return np.column_stack([
                np.bincount(group, weights=data[:, i]) / counts
                for i in range(data.shape[1])])

        return average(points), average(values)

    @staticmethod
    def unpack_rgb(rgb):
        # The float32 "rgb" field really holds the bits 0x00RRGGBB
        bits = np.ascontiguousarray(rgb, dtype=np.float32).view(np.uint32)
        return np.column_stack(((bits >> 16) & 0xFF, (bits >> 8) & 0xFF, bits & 0xFF))

    @staticmethod
    def pack_rgb(colors):
        colors = np.rint(colors).astype(np.uint32)
        bits = (colors[:, 0] << 16) | (colors[:, 1] << 8) | colors[:, 2]
        return bits.view(np.float32)


def main():
    rclpy.init()
    node = PointCloudProcessing("point_cloud_processing")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()