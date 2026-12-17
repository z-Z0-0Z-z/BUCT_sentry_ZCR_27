#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
文件来源：本项目编写，参照 ZCR_27_sentry 同名文件（话题加 /sentry 前缀）。
文件作用：
  让大 yaw 连续旋转，扫开 Mid-360 的遮挡扇区。
  发布 /sentry/cmd_gimbal，mode=MODE_RATE，big_yaw_rate=spin_speed。

配套：
  sim_gimbal_adapter 需要 auto_spin_bigyaw=true，这样它只积分大 yaw，
  不会被遥控的绝对角度消息打断。
"""

import rclpy
from rclpy.node import Node
from sentry_interfaces.msg import GimbalCmd

class GimbalSpin(Node):
    def __init__(self):
        super().__init__('gimbal_spin')

        #可以通过ros2 run sentry_tools gimbal_spin --ros-args -p spin_speed:=2.0覆盖掉原值
        self.declare_parameter('spin_speed', 3.0)      # rad/s
        self.declare_parameter('publish_rate', 10.0)   # Hz

        self.spin_speed = self.get_parameter('spin_speed').value
        rate = self.get_parameter('publish_rate').value

        self.pub = self.create_publisher(GimbalCmd, '/sentry/cmd_gimbal', 10)
        self.timer = self.create_timer(1.0 / rate, self.on_timer)

        self.get_logger().info(
            'gimbal_spin 启动，大 yaw 角速度 %.2f rad/s' % self.spin_speed
        )

    def on_timer(self):
        msg = GimbalCmd()
        msg.mode = GimbalCmd.MODE_RATE
        msg.big_yaw_rate = self.spin_speed
        msg.small_yaw_rate = 0.0
        msg.pitch_rate = 0.0
        self.pub.publish(msg)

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