#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
① 收到一帧点云
PointCloud2 · 10 Hz · 坐标系 mid360s
② 转到 base_link，按距离过滤
去掉 0.45 m 内的自车结构，保留 12 m 内
③ 转到 odom，按高度过滤，累积 2.5 秒
只在 odom 里攒点：高度 0.12–0.45 m
④ 定时转回 base_link，压成 720 线
体素降采样 → 角度分箱 → 发布 /sentry/scan

文件来源：本项目编写，参照 ZCR_27_sentry 同名文件（发布话题按本项目加 /sentry 前缀）。
文件作用：
  Mid-360 多帧累积 -> /sentry/scan。
  3D 雷达一帧一帧的点云，拼成一张 Nav2 能看懂的 2D 扫描图
  Nav2 的胃口 ：它要的是`LaserScan` ，也就是“一圈 720 个数字，每个数字表示那个方向最近的墙有多远”。
  Mid-360 给的东西 ：`PointCloud2` ，几万个三维点`(x, y, z)` 。
  1. 大 yaw 以 3 rad/s 连续转；
  2. 把最近 2.5 秒 的多帧点云攒起来；
  3. 拼成一整圈，再压成 720 个距离值。
  为什么是 2.5 秒？因为`3 rad/s × 2.5 s = 7.5 rad` ，大于一圈`2π ≈ 6.28 rad` ，保证每个方向都被扫到过。

流程：
  1) 每帧点云：base_link 下过滤距离和自车半径；
  2) 用同一时刻的 TF 转到 odom，按竖直方向过滤高度后累积；
  3) 定时把 odom 累积点转到当前 base_link；
  4) 体素降采样后按角度分箱，发布 /sentry/scan。
"""

import math
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from tf2_ros import Buffer, TransformException, TransformListener

def quat_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n == 0.0:
        return np.eye(3, dtype=np.float32)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float32)

#把点从一个坐标系搬到另一个
def apply_transform(points, transform):
    t = transform.transform.translation
    R = quat_to_matrix(transform.transform.rotation)
    return points @ R.T + np.array([t.x, t.y, t.z], dtype=np.float32)

class Mid360ScanAccumulator(Node):
    def __init__(self):
        super().__init__('mid360_scan_accumulator')

        self.declare_parameter('target_frame', 'base_link')#最终 /scan 的坐标系，必须是车体
        self.declare_parameter('accum_frame', 'odom')#攒点用的固定世界系
        self.declare_parameter('window_sec', 2.5)#攒多少秒的点
        self.declare_parameter('publish_rate', 10.0)#/scan 每秒发几次
        self.declare_parameter('min_height', 0.12)#只保留离车体 0.12 m 以上的点
        self.declare_parameter('max_height', 0.45)#只保留离车体 0.45 m 以下的点
        self.declare_parameter('range_min', 0.3)#太近的点不要
        self.declare_parameter('range_max', 12.0)#太远的点不要
        self.declare_parameter('self_radius', 0.45)#车体自己的半径，圈内的点不要
        self.declare_parameter('voxel_size', 0.05)#体素大小，体素降采样的格子大小（5 cm）
        self.declare_parameter('angle_bins', 720)#角度分箱数一圈切成多少份
        self.declare_parameter('point_step', 2)#点采样步长，每 2 个点取 1 个，降低计算量

        self.target_frame = self.get_parameter('target_frame').value
        self.accum_frame = self.get_parameter('accum_frame').value
        self.window = self.get_parameter('window_sec').value
        self.min_height = self.get_parameter('min_height').value
        self.max_height = self.get_parameter('max_height').value
        self.range_min = self.get_parameter('range_min').value
        self.range_max = self.get_parameter('range_max').value
        self.self_radius = self.get_parameter('self_radius').value
        self.voxel = self.get_parameter('voxel_size').value
        self.n_bins = int(self.get_parameter('angle_bins').value)
        self.point_step = int(self.get_parameter('point_step').value)
        
        #存 TF 的“时间表”
        self.tf_buffer = Buffer()
        #`TransformListener` ：订阅`/tf` ，把收到的变换往`Buffer` 里塞
        self.tf_listener = TransformListener(self.tf_buffer, self)

        #`pending` ：还没处理的点云，最多存 10 帧。满了会自动挤掉最老的。
        self.pending = deque(maxlen=10)
        self.buffer = deque()  #已经转到`odom` 的点，(时间戳, N×3 的点数组)
        
        
        self.pub = self.create_publisher(LaserScan, '/sentry/scan', 10)
        
        self.sub = self.create_subscription(
            PointCloud2, '/sentry/livox/lidar/pointcloud', self.on_cloud, qos_profile_sensor_data
        )
        rate = self.get_parameter('publish_rate').value
        self.timer = self.create_timer(1.0 / rate, self.publish_scan)

        self.get_logger().info(
            'mid360_scan_accumulator 启动：窗口 %.1fs，%d 线' % (self.window, self.n_bins)
        )

    #收到一帧点云，先放到队列里，等定时器去处理
    def on_cloud(self, cloud):
        self.pending.append(cloud)

    #把一帧点云转到 odom，按高度过滤后累积
    def accumulate(self, cloud, stamp, tr_base, tr_odom):
        try:
            raw = read_points(cloud, field_names=('x', 'y', 'z'), skip_nans=True)
        except (AssertionError, ValueError) as exc:
            self.get_logger().warn('读点云失败: %s' % exc, throttle_duration_sec=2.0)
            return

        raw = raw[::self.point_step]
        pts = np.column_stack((raw['x'], raw['y'], raw['z']))
        pts = apply_transform(pts, tr_base)
        r_xy = np.hypot(pts[:, 0], pts[:, 1])
        mask = (r_xy >= max(self.range_min, self.self_radius)) & (r_xy <= self.range_max)
        pts_odom = apply_transform(pts[mask], tr_odom)

        # 底盘碰撞或运动时会倾斜，按 odom 的竖直轴筛掉地面。
        height = pts_odom[:, 2] - tr_odom.transform.translation.z
        pts_odom = pts_odom[(height >= self.min_height) & (height <= self.max_height)]
        if len(pts_odom):
            self.buffer.append((stamp.nanoseconds, pts_odom))
    
    #定时器每 0.1 秒跑一次，把队列里的点云处理成 /sentry/scan
    def publish_scan(self):
        now = self.get_clock().now().nanoseconds
        cutoff = now - int(self.window * 1e9)
        while self.pending:
            cloud = self.pending[0]
            stamp = Time.from_msg(cloud.header.stamp)
            if stamp.nanoseconds < cutoff:
                self.pending.popleft()
                continue
            try:
                tr_base = self.tf_buffer.lookup_transform(
                    self.target_frame, cloud.header.frame_id, stamp)
                tr_odom = self.tf_buffer.lookup_transform(
                    self.accum_frame, self.target_frame, stamp)
            except TransformException:
                # 让执行器先接收 TF。过时的点云不会阻塞后续帧。
                if now - stamp.nanoseconds > 500_000_000:
                    self.pending.popleft()
                    continue
                break
            self.pending.popleft()
            self.accumulate(cloud, stamp, tr_base, tr_odom)

        while self.buffer and self.buffer[0][0] < cutoff:
            self.buffer.popleft()
        if not self.buffer:
            return

        try:
            tr = self.tf_buffer.lookup_transform(
                self.target_frame, self.accum_frame, Time())
        except TransformException:
            return

        pts = np.concatenate([p for _, p in self.buffer], axis=0)
        pts = apply_transform(pts, tr)

        # 体素降采样
        keys = np.floor(pts / self.voxel).astype(np.int64)
        _, idx = np.unique(keys, axis=0, return_index=True)
        pts = pts[idx]

        r = np.hypot(pts[:, 0], pts[:, 1])
        theta = np.arctan2(pts[:, 1], pts[:, 0])

        ranges = np.full(self.n_bins, np.inf, dtype=np.float32)
        angle_min = -math.pi
        inc = 2.0 * math.pi / self.n_bins
        valid = (r >= self.range_min) & (r <= self.range_max)
        bins = np.floor((theta + math.pi) / inc).astype(np.int32) % self.n_bins
        if np.any(valid):
            np.minimum.at(ranges, bins[valid], r[valid].astype(np.float32))

        scan = LaserScan()
        scan.header.stamp = tr.header.stamp
        scan.header.frame_id = self.target_frame
        scan.angle_min = angle_min
        scan.angle_max = angle_min + (self.n_bins - 1) * inc
        scan.angle_increment = inc
        scan.time_increment = 0.0
        scan.scan_time = 1.0 / self.get_parameter('publish_rate').value
        scan.range_min = self.range_min
        scan.range_max = self.range_max
        scan.ranges = ranges.tolist()
        self.pub.publish(scan)

def main():
    rclpy.init()
    node = Mid360ScanAccumulator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()