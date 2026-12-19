#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
文件来源：本项目编写。
文件作用：
  哨兵巡逻决策树。用一个小型行为树引擎驱动 Nav2：
    Fallback(
      Sequence(选择航点, 导航, 等待),
      失败恢复
    )

  行为树语义：
    Sequence：子节点依次执行，任一失败则整体失败
    Fallback：子节点依次尝试，任一成功则整体成功
    RUNNING：还在执行，下一拍继续 tick 这个节点
    SUCCESS：成功，进入父节点的下一个子节点
    FAILURE：失败，交回父节点处理

  航点默认在 RMUL 2027 3V3 场地的空旷区域，可通过参数覆盖。

命名空间说明：
  BasicNavigator 传了 namespace='sentry'，所以它发的 /sentry/navigate_to_pose
  action、订阅的 /sentry/amcl_pose 都在 /sentry 下，和 Nav2 的命名空间对上。
"""

import math
import time
from enum import Enum

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


# 行为树节点的三种返回值
class Status(Enum):
    SUCCESS = 1    # 成功
    FAILURE = 2    # 失败
    RUNNING = 3    # 还在执行中


# 所有行为树节点的基类：每个节点都要实现 tick()
class Node:
    def tick(self):
        raise NotImplementedError


# Sequence（顺序节点）：像“AND”，子节点依次执行，全部成功才算成功
class Sequence(Node):
    def __init__(self, children):
        self.children = children
        self.index = 0          # 当前执行到第几个子节点

    def tick(self):
        while self.index < len(self.children):
            status = self.children[self.index].tick()
            if status == Status.RUNNING:
                # 子节点还没做完，下一拍继续 tick 同一个
                return Status.RUNNING
            if status == Status.FAILURE:
                # 任一子节点失败 → 整个 Sequence 失败，游标归零
                self.index = 0
                return Status.FAILURE
            # 当前子节点成功，继续下一个
            self.index += 1
        # 所有子节点都成功 → 整个 Sequence 成功
        self.index = 0
        return Status.SUCCESS


# Fallback（回退节点）：像“OR”，子节点依次尝试，任一成功就算成功
class Fallback(Node):
    def __init__(self, children):
        self.children = children
        self.index = 0

    def tick(self):
        while self.index < len(self.children):
            status = self.children[self.index].tick()
            if status == Status.RUNNING:
                return Status.RUNNING
            if status == Status.SUCCESS:
                # 有一个子节点成功 → 整个 Fallback 成功
                self.index = 0
                return Status.SUCCESS
            # 当前子节点失败，换下一个试试
            self.index += 1
        # 全部失败 → 整个 Fallback 失败
        self.index = 0
        return Status.FAILURE


# Action（动作节点）：把普通函数包成行为树节点
class Action(Node):
    def __init__(self, name, func):
        self.name = name
        self.func = func

    def tick(self):
        return self.func()


# 动作 1：从航点表里选下一个航点，生成 PoseStamped 放进 context['goal']
class SelectWaypoint(Action):
    def __init__(self, nav, context, xs, ys, yaws):
        self.nav = nav
        self.context = context
        self.xs = xs
        self.ys = ys
        self.yaws = yaws
        self.index = 0
        super().__init__('SelectWaypoint', self.do)

    def do(self):
        if not self.xs:
            return Status.FAILURE

        goal = PoseStamped()
        goal.header.frame_id = 'map'      # 航点在 map 坐标系下
        goal.header.stamp = self.nav.get_clock().now().to_msg()
        goal.pose.position.x = float(self.xs[self.index])
        goal.pose.position.y = float(self.ys[self.index])
        goal.pose.position.z = 0.0

        # 把 yaw 角转成四元数（只绕 Z 轴转，所以 x=y=0）
        yaw = float(self.yaws[self.index])
        goal.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.orientation.w = math.cos(yaw / 2.0)

        self.context['goal'] = goal
        self.nav.get_logger().info(
            '[BT] 选择航点 %d: (%.2f, %.2f, yaw=%.2f)'
            % (self.index, goal.pose.position.x, goal.pose.position.y, yaw)
        )
        # 游标 +1，绕一圈后回到 0，循环巡逻
        self.index = (self.index + 1) % len(self.xs)
        return Status.SUCCESS


# 动作 2：把 context['goal'] 发给 Nav2，等它走到
class Navigate(Action):
    def __init__(self, nav, context):
        self.nav = nav
        self.context = context
        self.active = False     # 是否已经发过目标、正在等结果
        super().__init__('Navigate', self.do)

    def do(self):
        if 'goal' not in self.context:
            return Status.FAILURE

        if not self.active:
            # 第一次 tick：把目标发给 Nav2（异步，不等走完）
            self.nav.goToPose(self.context['goal'])
            self.active = True
            return Status.RUNNING

        if not self.nav.isTaskComplete():
            # Nav2 还在走，继续等
            return Status.RUNNING

        # 走完了，看结果
        result = self.nav.getResult()
        self.active = False
        if result == TaskResult.SUCCEEDED:
            self.nav.get_logger().info('[BT] 导航成功')
            return Status.SUCCESS

        self.nav.get_logger().warn('[BT] 导航失败，进入恢复')
        return Status.FAILURE


# 动作 3：在航点上等待几秒
class Wait(Action):
    def __init__(self, seconds):
        self.seconds = seconds
        self.start = None       # 开始等待的时间戳
        super().__init__('Wait', self.do)

    def do(self):
        if self.start is None:
            self.start = time.time()
            return Status.RUNNING
        if time.time() - self.start < self.seconds:
            return Status.RUNNING
        self.start = None
        return Status.SUCCESS


# 恢复动作：本轮导航失败时，等 2 秒再重来（避免立刻重试死循环）
class Recover(Action):
    def __init__(self):
        self.start = None
        super().__init__('Recover', self.do)

    def do(self):
        if self.start is None:
            self.start = time.time()
            return Status.RUNNING
        if time.time() - self.start < 2.0:
            return Status.RUNNING
        self.start = None
        return Status.SUCCESS


def main():
    rclpy.init()
    # namespace='sentry'：action 客户端、amcl_pose 订阅都在 /sentry 下
    nav = BasicNavigator(node_name='sentry_patrol', namespace='sentry')

    # 默认航点：已在 Nav2 中验证可达的空旷点
    # 第一个航点不要选当前出生点，避免“原地导航”被进度检查判失败
    # 终点朝向统一用 0：巡逻不要求特定朝向，减少终点原地旋转失败
    default_x = [9.0, 6.0, 2.0, 10.05]
    default_y = [6.0, 6.0, 2.0, 3.20]
    default_yaw = [0.0, 0.0, 0.0, 0.0]

    # 把航点表声明成 ROS 参数，方便 launch 时用参数覆盖
    nav.declare_parameter('waypoints_x', default_x)
    nav.declare_parameter('waypoints_y', default_y)
    nav.declare_parameter('waypoints_yaw', default_yaw)

    xs = nav.get_parameter('waypoints_x').value
    ys = nav.get_parameter('waypoints_y').value
    yaws = nav.get_parameter('waypoints_yaw').value

    # 等 Nav2 完全激活（amcl active、收到 amcl_pose、bt_navigator active）
    nav.get_logger().info('等待 Nav2 激活...')
    nav.waitUntilNav2Active()
    nav.get_logger().info('Nav2 已激活，开始巡逻决策树')

    # context 用来在行为树节点之间传递“当前航点”
    context = {}
    # 根节点：先按顺序走“选点 → 导航 → 等待 2 秒”，失败就执行恢复
    root = Fallback([
        Sequence([
            SelectWaypoint(nav, context, xs, ys, yaws),
            Navigate(nav, context),
            Wait(2.0),
        ]),
        Recover(),
    ])

    try:
        # 主循环：不断 tick 根节点，每拍之间 spin 一下让回调有机会执行
        while rclpy.ok():
            status = root.tick()
            if status == Status.SUCCESS:
                nav.get_logger().info('[BT] 一轮巡逻完成')
            elif status == Status.FAILURE:
                nav.get_logger().warn('[BT] 本轮失败，重新开始')
            rclpy.spin_once(nav, timeout_sec=0.05)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            nav.cancelTask()   # 退出前取消正在执行的导航任务
        nav.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
