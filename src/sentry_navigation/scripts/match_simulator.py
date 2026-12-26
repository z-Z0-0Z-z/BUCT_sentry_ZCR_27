#!/usr/bin/env python3
"""可复现的比赛状态模拟。只发布裁判状态类数据，不控制底盘。"""

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sentry_interfaces.msg import MatchState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


class MatchSimulator(Node):
    def __init__(self):
        super().__init__('match_simulator')
        defaults = {
            'preparation_seconds': 3.0, 'duration_seconds': 90.0, 'publish_period': 0.2,
            'team_color': 'blue', 'supply_bounds': [9.5, 12.0, 0.0, 2.0],
            'supply_margin': 0.30, 'supply_dwell_seconds': 3.0,
            'event_times': [0.0, 12.0, 24.0, 36.0, 57.0, 70.0, 80.0],
            'event_health_percent': [100.0, 90.0, 65.0, 25.0, -1.0, 60.0, -1.0],
            'event_ammo_remaining': [80, 60, 38, 10, -1, 45, -1],
            'event_own_control': [100.0, 100.0, 85.0, 70.0, 50.0, 38.0, 30.0],
            'event_opponent_control': [100.0, 90.0, 80.0, 75.0, 42.0, 50.0, 24.0],
            'event_center_owner': [0, 1, 2, 2, 1, 2, 1],
            'event_center_contested': [False, False, True, True, False, True, False],
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.times = self.param('event_times')
        self.fields = [(name.removeprefix('event_'), self.param(name))
                       for name in defaults if name.startswith('event_') and name != 'event_times']
        if (not self.times or self.times[0] != 0.0 or any(a >= b for a, b in zip(self.times, self.times[1:]))
                or any(len(values) != len(self.times) for _, values in self.fields)
                or self.times[-1] >= self.param('duration_seconds')):
            raise ValueError('比赛事件时间必须从零严格递增，且各状态数组长度一致、事件发生在比赛内')
        bounds = self.param('supply_bounds')
        margin = self.param('supply_margin')
        if (len(bounds) != 4 or bounds[1] - bounds[0] <= 2 * margin
                or bounds[3] - bounds[2] <= 2 * margin or margin < 0.0):
            raise ValueError('supply_bounds 应为有效的 [xmin, xmax, ymin, ymax]')
        xmin, xmax, ymin, ymax = bounds
        if self.param('team_color') == 'red':
            xmin, xmax, ymin, ymax = 12.0 - xmax, 12.0 - xmin, 8.0 - ymax, 8.0 - ymin
        self.supply_bounds = xmin + margin, xmax - margin, ymin + margin, ymax - margin
        self.start = None
        self.mode = 'WAIT_NAV'
        self.event = 0
        self.supply_since = None
        self.supplied = False
        self.state = MatchState(phase=MatchState.PREPARATION,
                                remaining_seconds=self.param('duration_seconds'),
                                health_percent=100.0, ammo_remaining=80,
                                own_control=100.0, opponent_control=100.0,
                                center_owner=MatchState.CENTER_NEUTRAL)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(String, 'decision_state', self.on_decision, 10)
        self.pub = self.create_publisher(MatchState, 'match_state', 10)
        self.create_timer(self.param('publish_period'), self.tick)
        self.get_logger().info('比赛状态仿真已启动，等待决策节点就绪')

    def param(self, name):
        return self.get_parameter(name).value

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_decision(self, msg):
        self.mode = msg.data

    def in_supply(self, now):
        try:
            tr = self.buffer.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return False
        if now - Time.from_msg(tr.header.stamp).nanoseconds / 1e9 > 0.5:
            return False
        p = tr.transform.translation
        xmin, xmax, ymin, ymax = self.supply_bounds
        return xmin <= p.x <= xmax and ymin <= p.y <= ymax

    def apply_event(self, index):
        for field, values in self.fields:
            value = values[index]
            if field == 'center_contested' or value >= 0:
                setattr(self.state, field, value)
        self.get_logger().info(
            f'比赛事件 {index + 1}：血量 {self.state.health_percent:.0f}%，'
            f'弹量 {self.state.ammo_remaining}，控制度 {self.state.own_control:.0f} / '
            f'{self.state.opponent_control:.0f}，中央归属 {self.state.center_owner}')

    def tick(self):
        now = self.now()
        # 先等 Gazebo 时钟和导航就绪，避免晚启动的节点在 /clock 第一帧前记下零时刻。
        if self.start is None and now > 0.0 and self.mode != 'WAIT_NAV':
            self.start = now
        if self.start is None or now - self.start < self.param('preparation_seconds'):
            self.pub.publish(self.state)
            return
        if self.state.phase == MatchState.FINISHED:
            self.pub.publish(self.state)
            return
        elapsed = now - self.start - self.param('preparation_seconds')
        duration = self.param('duration_seconds')
        self.state.remaining_seconds = max(0.0, duration - elapsed)
        if elapsed >= duration:
            if self.state.phase != MatchState.FINISHED:
                self.get_logger().info('模拟比赛结束')
            self.state.phase = MatchState.FINISHED
            self.pub.publish(self.state)
            return
        self.state.phase = MatchState.ACTIVE
        while self.event < len(self.times) and elapsed >= self.times[self.event]:
            self.apply_event(self.event)
            self.event += 1
            if self.state.own_control <= 0.0 or self.state.opponent_control <= 0.0:
                self.state.phase = MatchState.FINISHED
                self.get_logger().info('模拟比赛结束：一方控制度归零')
                self.pub.publish(self.state)
                return

        # 补给成功取决于车辆实际到达并停留，避免仅靠定时切换跳过导航任务。
        if self.mode == 'SUPPLY' and self.in_supply(now):
            if self.supply_since is None:
                self.supply_since = now
            if not self.supplied and now - self.supply_since >= self.param('supply_dwell_seconds'):
                self.state.health_percent = 100.0
                self.state.ammo_remaining = 80
                self.supplied = True
                self.get_logger().info('车辆在补给区完成模拟补给')
        else:
            self.supply_since = None
            self.supplied = False
        self.pub.publish(self.state)


def main():
    rclpy.init()
    node = MatchSimulator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
