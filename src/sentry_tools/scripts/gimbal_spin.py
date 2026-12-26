#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
文件来源：本项目编写，参照 ZCR_27_sentry 同名文件（话题加 /sentry 前缀）。
文件作用：
  让大 yaw 连续旋转，扫开 Mid-360 的遮挡扇区。
  发布 /sentry/cmd_gimbal，mode=MODE_RATE，big_yaw_rate=spin_speed。

  仿真里由 sim.launch.py 自动启动，并传 wait_for_odom:=true：
  FAST-LIO 初始化要求静止，所以先等 /sentry/odom 出现（说明 LIO 已出第一帧），
  再等 start_delay 秒后才开始发布旋转指令，避免一启动就转导致 LIO 初始化失败。

配套：
  sim_gimbal_adapter 需要 auto_spin_bigyaw=true，这样它只积分大 yaw，
  正常扫描期间不会被遥控的绝对角度消息打断；穿洞准备时暂停旋转。
"""

import rclpy
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from sentry_interfaces.msg import GimbalCmd
from std_msgs.msg import Bool


class GimbalSpin(Node):
    def __init__(self):
        super().__init__('gimbal_spin')

        #可以通过ros2 run sentry_tools gimbal_spin --ros-args -p spin_speed:=2.0覆盖掉原值
        self.declare_parameter('spin_speed', 3.0)      # rad/s
        self.declare_parameter('publish_rate', 10.0)   # Hz
        # 是否等 LIO 输出里程计后再开始转（sim.launch.py 自动启动时设为 True）
        self.declare_parameter('wait_for_odom', False)
        self.declare_parameter('odom_topic', '/sentry/odom')
        self.declare_parameter('start_delay', 3.0)     # 收到第一帧 odom 后再等多久（秒）

        self.spin_speed = self.get_parameter('spin_speed').value
        rate = self.get_parameter('publish_rate').value
        self.wait_for_odom = self.get_parameter('wait_for_odom').value
        self.start_delay = self.get_parameter('start_delay').value

        self.odom_time = None      # 收到第一帧 odom 的时间（None=还没收到）
        self.spinning = False      # 是否已经开始发布旋转指令
        self.hold_until = self.get_clock().now()
        self.create_subscription(Bool, '/sentry/tunnel_gimbal_hold', self.on_tunnel_hold, 10)

        if self.wait_for_odom:
            self.odom_sub = self.create_subscription(
                Odometry, self.get_parameter('odom_topic').value,
                self.on_odom, 10)

        self.pub = self.create_publisher(GimbalCmd, '/sentry/cmd_gimbal', 10)
        self.timer = self.create_timer(1.0 / rate, self.on_timer)

        self.get_logger().info(
            'gimbal_spin 启动，大 yaw 角速度 %.2f rad/s%s'
            % (self.spin_speed, '（等 LIO 里程计后再转）' if self.wait_for_odom else '')
        )

    def on_odom(self, msg):
        # 只记录第一次收到 odom 的时刻，作为“LIO 已出第一帧”的标志
        if self.odom_time is None:
            self.odom_time = self.get_clock().now()
            self.get_logger().info(
                '收到 %s，%.1f 秒后开始旋转'
                % (self.get_parameter('odom_topic').value, self.start_delay)
            )

    def on_timer(self):
        if self.get_clock().now() < self.hold_until:
            return
        # 等 LIO 初始化：没收到 odom 或还在 start_delay 内就先不转
        if self.wait_for_odom:
            if self.odom_time is None:
                return
            elapsed = (self.get_clock().now() - self.odom_time).nanoseconds / 1e9
            if elapsed < self.start_delay:
                return
            if not self.spinning:
                self.spinning = True
                self.get_logger().info('LIO 已就绪，开始旋转大 yaw')

        msg = GimbalCmd()
        msg.mode = GimbalCmd.MODE_RATE
        msg.big_yaw_rate = self.spin_speed
        msg.small_yaw_rate = 0.0
        msg.pitch_rate = 0.0
        self.pub.publish(msg)

    def on_tunnel_hold(self, msg):
        # 短租期保证导航代理退出后可以恢复原有扫描。
        self.hold_until = self.get_clock().now() + Duration(seconds=0.4 if msg.data else 0.0)


def main():
    rclpy.init()
    node = GimbalSpin()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
