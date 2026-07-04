"""Accumulate GO2 3D lidar clouds and height-filter for 2D scan conversion.

Pipeline inspired by FishPlusDragon/unitree-go2-slam-toolbox go2_perception.
"""

from __future__ import annotations

import struct
from collections import deque
from typing import Deque, Iterable, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField


def _pc2_field_map(msg: PointCloud2) -> dict:
    return {field.name: field for field in msg.fields}


def _iter_xyz(msg: PointCloud2) -> Iterable[Tuple[float, float, float]]:
    fields = _pc2_field_map(msg)
    if not all(name in fields for name in ('x', 'y', 'z')):
        return

    point_step = msg.point_step
    data = msg.data
    x_off = fields['x'].offset
    y_off = fields['y'].offset
    z_off = fields['z'].offset
    count = msg.width * msg.height

    for i in range(count):
        base = i * point_step
        x = struct.unpack_from('f', data, base + x_off)[0]
        y = struct.unpack_from('f', data, base + y_off)[0]
        z = struct.unpack_from('f', data, base + z_off)[0]
        if not (x == x and y == y and z == z):
            continue
        yield x, y, z


class CloudAccumulator(Node):
    def __init__(self):
        super().__init__('cloud_accumulation')

        self.declare_parameter('cloud_in', '/utlidar/cloud_base')
        self.declare_parameter('cloud_out', '/go2_follow/cloud_accumulated')
        self.declare_parameter('max_clouds', 25)
        self.declare_parameter('publish_rate', 10.0)
        self.declare_parameter('min_height', 0.1)
        self.declare_parameter('max_height', 0.5)
        self.declare_parameter('output_frame', 'base_link')

        cloud_in = self.get_parameter('cloud_in').value
        cloud_out = self.get_parameter('cloud_out').value
        self.max_clouds = int(self.get_parameter('max_clouds').value)
        self.min_height = float(self.get_parameter('min_height').value)
        self.max_height = float(self.get_parameter('max_height').value)
        self.output_frame = self.get_parameter('output_frame').value

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self._clouds: Deque[PointCloud2] = deque(maxlen=max(self.max_clouds, 1))
        self._pub = self.create_publisher(PointCloud2, cloud_out, sensor_qos)
        self.create_subscription(PointCloud2, cloud_in, self._cloud_cb, sensor_qos)

        rate = max(float(self.get_parameter('publish_rate').value), 1.0)
        self.create_timer(1.0 / rate, self._publish_accumulated)

        self.get_logger().info(
            f'Cloud accumulation: {cloud_in} -> {cloud_out} '
            f'(z in [{self.min_height}, {self.max_height}], frame={self.output_frame})'
        )

    def _cloud_cb(self, msg: PointCloud2) -> None:
        self._clouds.append(msg)

    def _filter_and_merge(self) -> PointCloud2:
        merged = PointCloud2()
        merged.header.stamp = self.get_clock().now().to_msg()
        merged.header.frame_id = self.output_frame
        merged.height = 1
        merged.is_bigendian = False
        merged.is_dense = False
        merged.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        merged.point_step = 12
        merged.row_step = 0
        merged.width = 0
        merged.data = bytearray()

        for cloud in self._clouds:
            for x, y, z in _iter_xyz(cloud):
                if self.min_height <= z <= self.max_height:
                    merged.data.extend(struct.pack('fff', x, y, z))
                    merged.width += 1

        merged.row_step = merged.width * merged.point_step
        return merged

    def _publish_accumulated(self) -> None:
        if not self._clouds:
            return
        msg = self._filter_and_merge()
        if msg.width > 0:
            self._pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CloudAccumulator()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()