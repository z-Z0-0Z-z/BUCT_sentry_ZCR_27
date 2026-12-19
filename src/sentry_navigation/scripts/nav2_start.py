#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
文件作用：
  手动激活 Nav2 的生命周期节点（lifecycle），分三步：
    1) 先激活定位栈：/sentry/lifecycle_manager_localization（map_server + amcl）
    2) 等 /sentry/scan 有新鲜数据，并且该时刻 map -> base_link 的 TF 已存在
    3) 再激活导航栈：/sentry/lifecycle_manager_navigation
       （controller_server、planner_server、bt_navigator 等）

为什么需要它：
  nav.launch.py 里 Nav2 是 autostart='false' 启动的，节点起来后停在
  unconfigured 状态，不会自己干活。如果让 Nav2 自动启动，可能在
  /sentry/scan 或 TF 还没就绪时就开始规划，costmap 拿到空数据甚至报错。
  所以由本节点按“定位 → 等输入 → 导航”的顺序手动拉起。

命名空间说明：
  本节点在 nav.launch.py 的 sentry_group 里启动，节点名是 /sentry/nav2_start，
  并且带 /tf -> tf 的重映射，所以 TransformListener 监听的是 /sentry/tf。
  生命周期管理器的服务名是绝对名，所以下面写成 /sentry/... 开头。
"""

import time

import rclpy
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener


class Nav2Start(Node):
    def __init__(self):
        super().__init__('nav2_start')

        # 两个生命周期管理器的节点名（绝对名，带 /sentry 命名空间）
        self.localization = '/sentry/lifecycle_manager_localization'
        self.navigation = '/sentry/lifecycle_manager_navigation'

        # TF 缓存：用来检查某个时刻 map -> base_link 是否存在。
        # TransformListener 默认订阅 /tf，靠 launch 里的
        # SetRemap('/tf','tf') 改成了 /sentry/tf。
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # 最近一帧 /sentry/scan 的 header（只存时间戳和 frame_id）
        self.last_scan = None
        self.scan_sub = self.create_subscription(
            LaserScan, '/sentry/scan', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, msg):
        # 每收到一帧扫描就记下 header，供 wait_for_inputs 判断数据是否新鲜
        self.last_scan = msg.header

    def activate(self, name):
        """调用生命周期管理器的 manage_nodes 服务，把一组节点拉成 active。

        参数 name：管理器节点名，例如 /sentry/lifecycle_manager_navigation
        返回 True 表示确认激活成功，False 表示超时或失败。
        """
        # manage_nodes：发 STARTUP 命令，管理器会依次 configure + activate 下面的节点
        client = self.create_client(ManageLifecycleNodes, name + '/manage_nodes')
        # is_active：查询管理器当前是否已经激活（用来兜底确认）
        status_client = self.create_client(Trigger, name + '/is_active')

        # 等 manage_nodes 服务出现（最多 60 秒）
        if not client.wait_for_service(timeout_sec=60.0):
            self.get_logger().error('等待生命周期服务超时: %s' % name)
            return False

        # 构造 STARTUP 请求并异步发送
        request = ManageLifecycleNodes.Request()
        request.command = ManageLifecycleNodes.Request.STARTUP
        startup = client.call_async(request)

        # 最多等 60 秒
        deadline = time.monotonic() + 60.0
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_until_future_complete(self, startup, timeout_sec=1.0)
            if startup.done():
                response = startup.result()
                if response is not None and response.success:
                    self.get_logger().info('已启动: %s' % name)
                    return True
                break

            # Fast DDS 可能丢掉启动响应，这里改查 manager 的实际状态：
            # 如果 is_active 返回 success=True，说明其实已经激活成功了
            if status_client.service_is_ready():
                status = status_client.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(self, status, timeout_sec=1.0)
                response = status.result()
                if response is not None and response.success:
                    self.get_logger().info('已确认激活: %s' % name)
                    return True
                if not status.done():
                    # 没返回就撤掉这个挂起的请求，下一轮重试
                    status_client.remove_pending_request(status)

        self.get_logger().error('生命周期启动未成功: %s' % name)
        return False

    def wait_for_inputs(self):
        """等 Nav2 的两样输入都就绪：
           1) /sentry/scan 收到过数据，且时间戳足够新（0.5 秒内）
           2) 该时刻 map -> base_link 的 TF 能查到
        """
        while rclpy.ok():
            # 每次 spin 0.1 秒，让订阅和 TF 回调有机会执行
            rclpy.spin_once(self, timeout_sec=0.1)
            scan = self.last_scan
            if scan is not None:
                stamp = Time.from_msg(scan.stamp)
                # 当前时间 - 扫描时间戳 = 数据有多“旧”（纳秒）
                age = self.get_clock().now().nanoseconds - stamp.nanoseconds
                # 0 <= age <= 0.5 秒，且该时刻 map->base_link TF 存在 → 就绪
                if (0 <= age <= 500_000_000
                        and self.tf_buffer.can_transform('map', scan.frame_id, stamp)):
                    return True
            # 每 10 秒打印一次提示，避免刷屏
            self.get_logger().info('等待新鲜 /scan 与对应时刻的地图定位',
                                   throttle_duration_sec=10.0)
        return False

    def start(self):
        """按顺序执行三步：定位 → 等输入 → 导航。"""
        return (self.activate(self.localization)
                and self.wait_for_inputs()
                and self.activate(self.navigation))


def main():
    rclpy.init()
    node = Nav2Start()
    try:
        if not node.start():
            return 1
        node.get_logger().info('Nav2 lifecycle 启动完成')
        return 0
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
