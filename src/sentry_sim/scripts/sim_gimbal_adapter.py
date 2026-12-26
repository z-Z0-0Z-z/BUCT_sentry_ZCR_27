#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
文件作用：
  仿真侧云台适配器，订阅 /sentry/cmd_gimbal（sentry_interfaces/GimbalCmd），
  把三个关节的目标折算成角速度，分别发布 std_msgs/Float64 到：
    /sentry/gimbal_controller/bigyaw_velocity
    /sentry/gimbal_controller/smallyaw_velocity
    /sentry/gimbal_controller/pitch_velocity
  由本包 gazebo_ros_joint_velocity 插件用速度电机驱动。

  为什么全部用速度：
    gazebo_ros_joint_pose_trajectory 每次回调都会 model_->SetWorldPose()，
    把整车 link 速度清零（实测 /joint_states velocity 和 IMU 陀螺恒为 0），
    底盘移动时云台抖动，FAST_LIO 在云台自旋时会发散。
    速度电机由物理引擎积分，速度和姿态一致。

  速度模式：大 yaw 直接用 big_yaw_rate；小 yaw / pitch 把角速度积分成目标角。
  绝对模式：三个关节都用 P 控制，把目标角折算成角速度。

  这样上层（导航/遥控/决策）只依赖 /sentry/cmd_gimbal，
  换到真机时只需要换掉本节点，改成串口/CAN 适配器。

参数：
  auto_spin_bigyaw  true 时大 yaw 由 gimbal_spin 连续驱动，
                    绝对角度消息只更新小 yaw / pitch，不打断大 yaw 扫描
  small_yaw_left    小 yaw 左限位（+90 度）
  small_yaw_right   小 yaw 右限位（-40 度）
  pitch_limit       pitch 限位
  bigyaw_kp         绝对角度模式下大 yaw 的 P 控制增益
  bigyaw_vmax       绝对角度模式下大 yaw 的最大角速度
  servo_kp          小 yaw / pitch 的 P 控制增益
  servo_vmax        小 yaw / pitch 的最大角速度
  cmd_timeout       速度指令超时（秒），超时后大 yaw 停在当前角度
"""

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64
from rclpy.duration import Duration

from sentry_interfaces.msg import GimbalCmd

class SimGimbalAdapter(Node):
    def __init__(self):
        super().__init__('sim_gimbal_adapter')

        # 三个关节的速度指令
        self.bigyaw_pub = self.create_publisher(
            Float64, '/sentry/gimbal_controller/bigyaw_velocity', 10
        )
        self.smallyaw_pub = self.create_publisher(
            Float64, '/sentry/gimbal_controller/smallyaw_velocity', 10
        )
        self.pitch_pub = self.create_publisher(
            Float64, '/sentry/gimbal_controller/pitch_velocity', 10
        )
        # 共用云台指令
        self.sub = self.create_subscription(
            GimbalCmd, '/sentry/cmd_gimbal', self.on_cmd, 10
        )
        # 关节反馈，用于绝对角度的 P 控制
        self.joint_sub = self.create_subscription(
            JointState, '/sentry/joint_states', self.on_joint_state, 10
        )
        self.hold_until = self.get_clock().now()
        self.create_subscription(Bool, '/sentry/tunnel_gimbal_hold', self.on_tunnel_hold, 10)

        # 当前目标角度
        self.big_yaw = 0.0
        self.small_yaw = 0.0
        self.pitch = 0.0
        # 当前反馈角
        self.cur_bigyaw = 0.0
        self.cur_smallyaw = 0.0
        self.cur_pitch = 0.0
        # 大 yaw 速度模式
        self.rate_mode = False
        self.bigyaw_velocity = 0.0

        # 参数：
        # auto_spin_bigyaw=True 时，大 yaw 由 gimbal_spin 节点连续驱动，
        # 绝对角度消息只更新小 yaw / pitch，不打断大 yaw 扫描。
        self.declare_parameter('auto_spin_bigyaw', False)
        self.declare_parameter('small_yaw_left', 1.5708)   # +90 度
        self.declare_parameter('small_yaw_right', 0.6981)  # -40 度
        self.declare_parameter('pitch_limit', 0.6)
        self.declare_parameter('bigyaw_kp', 10.0)
        self.declare_parameter('bigyaw_vmax', 2.0)
        self.declare_parameter('servo_kp', 10.0)
        self.declare_parameter('servo_vmax', 2.0)
        self.declare_parameter('cmd_timeout', 0.5)

        self.auto_spin = self.get_parameter('auto_spin_bigyaw').value
        self.small_left = self.get_parameter('small_yaw_left').value
        self.small_right = self.get_parameter('small_yaw_right').value
        self.pitch_limit = self.get_parameter('pitch_limit').value
        self.bigyaw_kp = self.get_parameter('bigyaw_kp').value
        self.bigyaw_vmax = self.get_parameter('bigyaw_vmax').value
        self.servo_kp = self.get_parameter('servo_kp').value
        self.servo_vmax = self.get_parameter('servo_vmax').value
        self.cmd_timeout = self.get_parameter('cmd_timeout').value
        self.last_time = self.get_clock().now()

        # 20Hz 发布当前目标：
        # 1) 避免 DDS 刚启动时一次发布丢消息；
        # 2) 让插件持续稳持速度目标；
        # 3) 速度模式超时后能及时停机。
        self.timer = self.create_timer(0.05, self.publish_commands)

        # 启动时先发一次回中，避免插件没有目标
        self.publish_commands()

    def clamp(self, value, limit):
        return max(-limit, min(limit, value))

    def clamp_small_yaw(self, value):
        return max(-self.small_right, min(self.small_left, value))

    def on_joint_state(self, msg):
        for name, attr in (
            ('bigyawjoint', 'cur_bigyaw'),
            ('smallyawjoint', 'cur_smallyaw'),
            ('pitchjoint', 'cur_pitch'),
        ):
            if name in msg.name:
                setattr(self, attr, msg.position[msg.name.index(name)])

    def on_cmd(self, msg):
        now = self.get_clock().now()
        tunnel_hold = now < self.hold_until
        dt = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now
        # 防止第一次收到速度指令时 dt 过大
        dt = min(max(dt, 0.0), 0.5)

        if msg.mode == GimbalCmd.MODE_RATE:
            if tunnel_hold:
                return
            # 速度模式：大 yaw 直接给角速度，小 yaw / pitch 继续按时间积分
            self.rate_mode = True
            self.bigyaw_velocity = msg.big_yaw_rate
            self.small_yaw += msg.small_yaw_rate * dt
            self.pitch += msg.pitch_rate * dt
        else:
            # 绝对角度模式
            # auto_spin 时保留大 yaw 连续旋转，只更新小 yaw / pitch
            if not self.auto_spin or tunnel_hold:
                self.rate_mode = False
                self.big_yaw = msg.big_yaw
            self.small_yaw = msg.small_yaw
            self.pitch = msg.pitch

        # 大 yaw 连续关节，不限幅；小 yaw 按真机范围限幅
        self.small_yaw = self.clamp_small_yaw(self.small_yaw)
        self.pitch = self.clamp(self.pitch, self.pitch_limit)

        self.publish_commands()

    def on_tunnel_hold(self, msg):
        if msg.data and self.get_clock().now() >= self.hold_until:
            self.rate_mode = False
            self.big_yaw = self.cur_bigyaw
        self.hold_until = self.get_clock().now() + Duration(seconds=0.4 if msg.data else 0.0)

    def servo_velocity(self, target, current, kp, vmax):
        # 连续关节角可能累计到几百弧度，取最短旋转方向
        err = target - current
        err = math.atan2(math.sin(err), math.cos(err))
        if abs(err) < 0.01:
            return 0.0
        return self.clamp(kp * err, vmax)

    def publish_commands(self):
        now = self.get_clock().now()

        # 速度模式超过 cmd_timeout 没有新指令时停机，
        # 否则 gimbal_spin 挂掉后电机会一直按最后的 3 rad/s 转。
        if self.rate_mode:
            age = (now - self.last_time).nanoseconds / 1e9
            if age > self.cmd_timeout:
                self.rate_mode = False
                self.big_yaw = self.cur_bigyaw

        # 大 yaw：速度模式直接给角速度；绝对角度模式用 P 控制
        if self.rate_mode:
            bigyaw_v = self.bigyaw_velocity
        else:
            bigyaw_v = self.servo_velocity(
                self.big_yaw, self.cur_bigyaw, self.bigyaw_kp,
                max(self.bigyaw_vmax, 3.5) if now < self.hold_until else self.bigyaw_vmax)

        smallyaw_v = self.servo_velocity(
            self.small_yaw, self.cur_smallyaw, self.servo_kp, self.servo_vmax)
        pitch_v = self.servo_velocity(
            self.pitch, self.cur_pitch, self.servo_kp, self.servo_vmax)

        self.bigyaw_pub.publish(Float64(data=bigyaw_v))
        self.smallyaw_pub.publish(Float64(data=smallyaw_v))
        self.pitch_pub.publish(Float64(data=pitch_v))

def main():
    rclpy.init()
    node = SimGimbalAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
