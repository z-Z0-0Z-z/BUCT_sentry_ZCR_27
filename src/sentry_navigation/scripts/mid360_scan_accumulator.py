#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
1、PointCloud2用来收（假雷达发的，消息用的是livox_ros_driver2的CustomMsg）点云
2、用tf2_ros把点云从雷达坐标系变换到base_link坐标系
3、把点云过滤成LaserScan消息，发布出去
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
#ROS2自带传感器的收发规则。雷达数据“丢了不补发”，收发双方规则要一致，否则收不到。
from rclpy.qos import qos_profile_sensor_data
#ROS2自带,把点云消息拆成一列一列的数
from sensor_msgs_py.point_cloud2 import read_points
#Python 中最著名的数学工具库
import numpy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from sensor_msgs.msg import LaserScan

def quat_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    n = numpy.sqrt(x * x + y * y + z * z + w * w)
    if n == 0.0:
        return numpy.eye(3, dtype=numpy.float32)
    x, y, z, w = x / n, y / n, z / n, w / n
    return numpy.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=numpy.float32)


def move_points(points, tf):
    t = tf.transform.translation
    R = quat_to_matrix(tf.transform.rotation)
    return points @ R.T + numpy.array([t.x, t.y, t.z], dtype=numpy.float32)


class ScanManager(Node):
    def __init__(self):
        super().__init__('scan_manager')
        self.sub = self.create_subscription(PointCloud2, '/livox/lidar/pointcloud', self.on_cloud, qos_profile_sensor_data)
        self.pub = self.create_publisher(LaserScan, '/scan', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def on_cloud(self, cloud):
        raw = read_points(cloud, field_names=('x', 'y', 'z'), skip_nans=True)
        pts = numpy.column_stack((raw['x'], raw['y'], raw['z']))
        
        try:
            tf = self.tf_buffer.lookup_transform('base_link', cloud.header.frame_id, Time())
        except TransformException:
            self.get_logger().warn('还没拿到 TF，跳过这帧', throttle_duration_sec=1.0)
            return
        pts = move_points(pts, tf)
        r_xy = numpy.hypot(pts[:, 0], pts[:, 1])
        keep = (r_xy >= 0.45) & (r_xy <= 12.0) & (pts[:, 2] >= 0.12) & (pts[:, 2] <= 0.45)
        pts = pts[keep]
        self.publish_scan(pts, cloud.header.stamp)

    def publish_scan(self, pts, stamp):
        r = numpy.hypot(pts[:, 0], pts[:, 1])
        theta = numpy.arctan2(pts[:, 1], pts[:, 0])

        n = 720
        inc = 2.0 * numpy.pi / n
        ranges = numpy.full(n, numpy.inf, dtype=numpy.float32)
        bins = numpy.floor((theta + numpy.pi) / inc).astype(numpy.int32) % n
        numpy.minimum.at(ranges, bins, r.astype(numpy.float32))

        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = 'base_link'
        scan.angle_min = -numpy.pi
        scan.angle_max = -numpy.pi + (n - 1) * inc
        scan.angle_increment = inc
        scan.time_increment = 0.0
        scan.scan_time = 0.1
        scan.range_min = 0.3
        scan.range_max = 12.0
        scan.ranges = ranges.tolist()
        self.pub.publish(scan)

def main():
    rclpy.init()
    node = ScanManager()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()