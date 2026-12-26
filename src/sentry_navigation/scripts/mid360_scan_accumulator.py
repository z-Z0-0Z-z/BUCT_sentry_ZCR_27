#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
① 收到一帧点云
PointCloud2 · 10 Hz · 坐标系 mid360s
② 转到 base_link，按距离过滤
去掉自车结构的方形轮廓及云台半径，保留 12 m 内
③ 转到 odom，按高度过滤，累积 2.5 秒
只在 odom 里攒点：高度由 launch 参数指定
④ 定时转回 base_link，压成 720 线
角度分箱 → 发布 /sentry/scan；完整旋转周期的障碍记忆发布 /sentry/scan_obstacles。
新鲜实测射线单独发布 /sentry/obstacle_clearing，用于清除已经移走的障碍。
最新单帧的低处点另外发布 /sentry/near_scan，用于穿洞及紧急制动。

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
  4) 按角度分箱直接取最近点，并分别发布定位及动态障碍扫描。
"""

import math
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32, read_points
from std_msgs.msg import Header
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
        self.declare_parameter('obstacle_window_sec', 4.5)
        self.declare_parameter('obstacle_clear_confirm_sec', 0.35)
        self.declare_parameter('publish_rate', 10.0)#/scan 每秒发几次
        self.declare_parameter('min_height', 0.08)#滤除地面并保留其他车辆底盘
        self.declare_parameter('max_height', 0.45)#只保留离车体 0.45 m 以下的点
        self.declare_parameter('range_min', 0.3)#太近的点不要
        self.declare_parameter('range_max', 12.0)#太远的点不要
        self.declare_parameter('self_radius', 0.38)#云台结构半径，另屏蔽底盘方形轮廓
        self.declare_parameter('angle_bins', 720)#角度分箱数一圈切成多少份
        self.declare_parameter('point_step', 2)#点采样步长，每 2 个点取 1 个，降低计算量

        self.target_frame = self.get_parameter('target_frame').value
        self.accum_frame = self.get_parameter('accum_frame').value
        self.window = self.get_parameter('window_sec').value
        self.obstacle_window = self.get_parameter('obstacle_window_sec').value
        self.clear_confirm_ns = int(self.get_parameter('obstacle_clear_confirm_sec').value * 1e9)
        self.min_height = self.get_parameter('min_height').value
        self.max_height = self.get_parameter('max_height').value
        self.range_min = self.get_parameter('range_min').value
        self.range_max = self.get_parameter('range_max').value
        self.self_radius = self.get_parameter('self_radius').value
        self.n_bins = int(self.get_parameter('angle_bins').value)
        self.point_step = int(self.get_parameter('point_step').value)
        
        #存 TF 的“时间表”
        self.tf_buffer = Buffer()
        #`TransformListener` ：订阅`/tf` ，把收到的变换往`Buffer` 里塞
        self.tf_listener = TransformListener(self.tf_buffer, self)

        #`pending` ：还没处理的点云，最多存 10 帧。满了会自动挤掉最老的。
        self.pending = deque(maxlen=10)
        self.buffer = deque()  #已经转到`odom` 的点，(时间戳, N×3 的点数组)
        self.obstacle_buffer = deque()
        self.last_obstacle_rays = None
        
        
        self.pub = self.create_publisher(LaserScan, '/sentry/scan', 10)
        self.obstacle_pub = self.create_publisher(LaserScan, '/sentry/scan_obstacles', 10)
        self.clearing_pub = self.create_publisher(PointCloud2, '/sentry/obstacle_clearing', 10)
        self.near_pub = self.create_publisher(LaserScan, '/sentry/near_scan', 10)
        self.traffic_pub = self.create_publisher(LaserScan, '/sentry/traffic_scan', 10)
        self.latest_cloud = None
        self.near_stamp = None
        
        self.sub = self.create_subscription(
            PointCloud2, '/sentry/livox/lidar/pointcloud', self.on_cloud, qos_profile_sensor_data
        )
        rate = self.get_parameter('publish_rate').value
        self.timer = self.create_timer(1.0 / rate, self.publish_scan)
        # 单帧近障碍检查独立于较重的多帧投影，缩短高速制动等待时间。
        self.near_timer = self.create_timer(0.5 / rate, self.publish_near_scan)

        self.get_logger().info(
            'mid360_scan_accumulator 启动：定位窗口 %.1fs，障碍记忆 %.1fs，%d 线'
            % (self.window, self.obstacle_window, self.n_bins)
        )

    #收到一帧点云，先放到队列里，等定时器去处理
    def on_cloud(self, cloud):
        self.pending.append(cloud)
        self.latest_cloud = cloud

    def base_points(self, cloud, tr_base):
        try:
            raw = read_points(cloud, field_names=('x', 'y', 'z'), skip_nans=True)
        except (AssertionError, ValueError) as exc:
            self.get_logger().warn('读点云失败: %s' % exc, throttle_duration_sec=2.0)
            return None

        raw = raw[::self.point_step]
        pts = np.column_stack((raw['x'], raw['y'], raw['z']))
        pts = apply_transform(pts, tr_base)
        r_xy = np.hypot(pts[:, 0], pts[:, 1])
        # 方形底盘的四个角需要屏蔽，但贴近车身的墙仍应保留。
        outside_base = np.max(np.abs(pts[:, :2]), axis=1) > 0.30
        mask = outside_base & (r_xy >= self.self_radius) & (r_xy <= self.range_max)
        return pts[mask]

    # 把一帧点云转到 odom，按高度过滤后累积。
    def accumulate(self, cloud, stamp, tr_base, tr_odom):
        pts = self.base_points(cloud, tr_base)
        if pts is None:
            return
        pts_odom = apply_transform(pts, tr_odom)

        # 底盘碰撞或运动时会倾斜，按 odom 的竖直轴筛掉地面。
        height = pts_odom[:, 2] - tr_odom.transform.translation.z
        pts_odom = pts_odom[(height >= self.min_height) & (height <= self.max_height)]
        if len(pts_odom):
            self.buffer.append((stamp.nanoseconds, pts_odom))
            # 清除射线必须从采集时的雷达实际位置出发。历史点转回车体系
            # 只能用于标障，不能从当前车辆中心重新模拟一次射线。
            sensor_position = apply_transform(
                np.zeros((1, 3), dtype=np.float32), tr_base)
            sensor_origin = apply_transform(sensor_position, tr_odom)[0]
            ray_points = self.remember_obstacles(stamp.nanoseconds, pts_odom, sensor_origin)
            sensor_rotation = (quat_to_matrix(tr_odom.transform.rotation)
                               @ quat_to_matrix(tr_base.transform.rotation))
            sensor_points = (ray_points - sensor_origin) @ sensor_rotation
            header = Header(stamp=cloud.header.stamp, frame_id=cloud.header.frame_id)
            self.clearing_pub.publish(create_cloud_xyz32(header, sensor_points.tolist()))

    def project_rays(self, points, origin):
        x = points[:, 0] - origin[0]
        y = points[:, 1] - origin[1]
        distances = np.hypot(x, y)
        angles = np.arctan2(y, x)
        bins = np.floor((angles + math.pi) * self.n_bins / (2 * math.pi)).astype(int) % self.n_bins
        return bins, distances

    def remember_obstacles(self, stamp, points, origin):
        # 一次更远的回波可能从另一高度越过车辆。用两帧各自的雷达原点
        # 确认视线均穿过旧点；标障和两张代价地图的清障使用同一判断。
        bins, distances = self.project_rays(points, origin)
        observed = np.full(self.n_bins, np.inf)
        np.minimum.at(observed, bins, distances)
        cutoff = stamp - int(self.obstacle_window * 1e9)
        retained = deque()
        guarded_bins = np.zeros(self.n_bins, dtype=bool)
        previous = self.last_obstacle_rays
        if previous is not None and not 0 < stamp - previous[0] <= self.clear_confirm_ns:
            previous = None
        for old_stamp, old_points in self.obstacle_buffer:
            if old_stamp < cutoff:
                continue
            old_bins, old_distances = self.project_rays(old_points, origin)
            rays = observed[old_bins]
            candidates = np.flatnonzero(np.isfinite(rays) & (rays > old_distances + 0.10))
            keep = np.ones(len(old_points), dtype=bool)
            if len(candidates) and previous is not None and old_stamp < previous[0]:
                old_view_bins, old_view_distances = self.project_rays(old_points[candidates], previous[1])
                old_view = previous[2][old_view_bins]
                confirmed = np.isfinite(old_view) & (old_view > old_view_distances + 0.10)
                keep[candidates[confirmed]] = False
            guarded_bins[old_bins[candidates[keep[candidates]]]] = True
            if np.any(keep):
                retained.append((old_stamp, old_points[keep]))
        retained.append((stamp, points))
        self.obstacle_buffer = retained
        self.last_obstacle_rays = (stamp, origin, observed)
        # 未复核的射线暂不发送，防止 costmap 先于障碍记忆删除该格。
        return points[(distances <= observed[bins] + 0.002) & ~guarded_bins[bins]]

    def publish_near_scan(self):
        # 使用最新点云及云台关节 TF，洞内即使 LIO 暂时失效也可检查前方来车。
        cloud = self.latest_cloud
        if cloud is None or cloud.header.stamp == self.near_stamp:
            return
        try:
            tr = self.tf_buffer.lookup_transform(
                self.target_frame, cloud.header.frame_id, Time.from_msg(cloud.header.stamp))
        except TransformException:
            return
        pts = self.base_points(cloud, tr)
        if pts is None:
            return
        # 横穿估计使用单帧车辆全高回波；洞内制动继续使用低处点。
        traffic = pts[(pts[:, 2] >= 0.06) & (pts[:, 2] <= self.max_height)
                      & (np.hypot(pts[:, 0], pts[:, 1]) <= 4.5)]
        self.traffic_pub.publish(self.make_scan(traffic, cloud.header.stamp))
        # 洞顶底面为 0.25m；只检查底盘和其他车辆可能占据的低处空间。
        pts = pts[(pts[:, 2] >= 0.04) & (pts[:, 2] <= 0.22)]
        self.near_pub.publish(self.make_scan(pts, cloud.header.stamp))
        self.near_stamp = cloud.header.stamp
    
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
        recent_cutoff = now - int(self.obstacle_window * 1e9)
        while self.obstacle_buffer and self.obstacle_buffer[0][0] < recent_cutoff:
            self.obstacle_buffer.popleft()
        if not self.buffer and not self.obstacle_buffer:
            return

        try:
            tr = self.tf_buffer.lookup_transform(
                self.target_frame, self.accum_frame, Time())
        except TransformException:
            return

        if self.buffer:
            pts = apply_transform(np.concatenate([p for _, p in self.buffer], axis=0), tr)
            self.pub.publish(self.make_scan(pts, tr.header.stamp))
        recent = [p for _, p in self.obstacle_buffer]
        if recent:
            points = apply_transform(np.concatenate(recent, axis=0), tr)
            self.obstacle_pub.publish(self.make_scan(points, tr.header.stamp))

    def make_scan(self, pts, stamp):
        # 直接取每个角度最近点，省去对长窗口重复执行三维体素排序。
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
        scan.header.stamp = stamp
        scan.header.frame_id = self.target_frame
        scan.angle_min = angle_min
        scan.angle_max = angle_min + (self.n_bins - 1) * inc
        scan.angle_increment = inc
        scan.time_increment = 0.0
        scan.scan_time = 1.0 / self.get_parameter('publish_rate').value
        scan.range_min = self.range_min
        scan.range_max = self.range_max
        scan.ranges = ranges.tolist()
        return scan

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
