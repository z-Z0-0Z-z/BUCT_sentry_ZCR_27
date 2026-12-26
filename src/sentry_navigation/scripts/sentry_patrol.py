#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""RMUL 比赛导航决策树，按实时比赛状态反复选择最高优先级分支。"""

import math
from enum import Enum

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from sentry_interfaces.msg import MatchState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


class Mode(Enum):
    WAIT_NAV = '等待导航就绪'
    WAIT_STATE = '等待比赛状态'
    WAIT_START = '赛前等待'
    FINISHED = '比赛结束'
    DISABLED = '车辆失去行动能力'
    SUPPLY = '返回补给区'
    OPENING = '开局争夺中央控制区'
    CAPTURE = '重新进入中央控制区'
    CONTEST = '中央受阻，换位争夺'
    GUARD = '固守中央控制区'
    ENDGAME_HOLD = '末段领先，维持控制区'
    ENDGAME_PUSH = '末段落后，争夺控制区'


class MatchPolicy:
    """响应式优先选择节点。每拍从最高优先级开始判断，补给分支带迟滞。"""

    def __init__(self, low_health, recovered_health, low_ammo, recovered_ammo,
                 opening_seconds, endgame_seconds):
        self.low_health = low_health
        self.recovered_health = recovered_health
        self.low_ammo = low_ammo
        self.recovered_ammo = recovered_ammo
        self.opening_seconds = opening_seconds
        self.endgame_seconds = endgame_seconds
        self.supplying = False
        self.active_since = None

    def select(self, state, now):
        if state is None:
            return Mode.WAIT_STATE
        if (state.phase != MatchState.ACTIVE or state.remaining_seconds <= 0.0
                or state.own_control <= 0.0 or state.opponent_control <= 0.0):
            self.supplying = False
            self.active_since = None
            return Mode.WAIT_START if state.phase == MatchState.PREPARATION else Mode.FINISHED
        if self.active_since is None:
            self.active_since = now
        if state.health_percent <= 0.0:
            return Mode.DISABLED

        # 优先保持续航。开始补给后，达到恢复阈值才返回场内，避免在两个目标间振荡。
        if state.health_percent <= self.low_health or state.ammo_remaining <= self.low_ammo:
            self.supplying = True
        if self.supplying:
            if (state.health_percent >= self.recovered_health
                    and state.ammo_remaining >= self.recovered_ammo):
                self.supplying = False
            else:
                return Mode.SUPPLY

        if state.remaining_seconds <= self.endgame_seconds:
            if state.own_control > state.opponent_control and state.center_owner == MatchState.CENTER_OWN:
                return Mode.ENDGAME_HOLD
            if state.own_control <= state.opponent_control:
                return Mode.ENDGAME_PUSH
        if state.center_contested:
            return Mode.CONTEST
        if state.center_owner == MatchState.CENTER_OWN:
            return Mode.GUARD
        if now - self.active_since < self.opening_seconds:
            return Mode.OPENING
        return Mode.CAPTURE


class MatchDecision(Node):
    def __init__(self):
        super().__init__('sentry_patrol')
        defaults = {
            'team_color': 'blue', 'match_state_timeout': 2.0,
            'low_health_percent': 35.0, 'recovered_health_percent': 80.0,
            'low_ammo': 15, 'recovered_ammo': 50,
            'opening_seconds': 12.0, 'endgame_seconds': 20.0,
            'retry_cooldown': 3.0, 'decision_period': 0.1,
            'hold_position_tolerance': 0.45,
            'contest_dwell_seconds': 2.5,
            'supply_poses': [10.65, 1.0, 0.0, 10.45, 1.55, 0.0, 11.25, 1.35, 0.0],
            'center_poses': [6.0, 4.0, 0.0, 5.65, 4.25, 0.0, 6.35, 3.75, 0.0],
            'contest_poses': [6.35, 3.5, 0.0, 5.65, 4.5, 0.0, 6.0, 4.0, 0.0],
            'guard_poses': [6.0, 3.7, 0.0, 6.0, 4.3, 0.0],
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        low_health = self.param('low_health_percent')
        recovered_health = self.param('recovered_health_percent')
        low_ammo = self.param('low_ammo')
        recovered_ammo = self.param('recovered_ammo')
        if not (0 <= low_health < recovered_health <= 100 and 0 <= low_ammo < recovered_ammo):
            raise ValueError('补给进入和退出阈值配置错误')
        self.policy = MatchPolicy(low_health, recovered_health, low_ammo, recovered_ammo,
                                  self.param('opening_seconds'), self.param('endgame_seconds'))
        self.team_color = self.param('team_color')
        if self.team_color not in ('blue', 'red'):
            raise ValueError('team_color 应为 blue 或 red')
        center = self.read_poses('center_poses')
        contest = self.read_poses('contest_poses')
        guard = self.read_poses('guard_poses')
        self.destinations = {
            Mode.SUPPLY: self.read_poses('supply_poses'),
            Mode.OPENING: center,
            Mode.CAPTURE: center,
            Mode.CONTEST: contest,
            Mode.GUARD: guard,
            Mode.ENDGAME_HOLD: guard,
            Mode.ENDGAME_PUSH: contest,
        }

        self.state = None
        self.state_stamp = -math.inf
        self.mode = None
        self.reached_pose = None
        self.reached_at = None
        self.next_index = 0
        self.cooldown = {}
        self.nav_ready = False
        self.ready_future = None
        self.ready_check_at = 0.0
        self.ready_request_at = 0.0
        self.active_target = None
        self.send_future = None
        self.goal_handle = None
        self.result_future = None
        self.cancel_future = None
        self.cancel_retry_at = 0.0
        self.cancel_requested = False

        self.navigator = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.lifecycle = self.create_client(GetState, 'bt_navigator/get_state')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(MatchState, 'match_state', self.on_match_state, 10)
        self.mode_pub = self.create_publisher(String, 'decision_state', 10)
        self.create_timer(self.param('decision_period'), self.tick)
        self.get_logger().info('比赛决策树已启动，等待导航和比赛状态')

    def param(self, name):
        return self.get_parameter(name).value

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def read_poses(self, name):
        values = self.param(name)
        if not values or len(values) % 3 or not all(math.isfinite(v) for v in values):
            raise ValueError(f'{name} 应为非空的 x,y,yaw 三元组数组')
        result = []
        for x, y, yaw in zip(values[::3], values[1::3], values[2::3]):
            if self.team_color == 'red':
                x, y = 12.0 - x, 8.0 - y
                yaw = math.atan2(math.sin(yaw + math.pi), math.cos(yaw + math.pi))
            result.append((x, y, yaw))
        return result

    def on_match_state(self, msg):
        if (msg.phase not in (MatchState.PREPARATION, MatchState.ACTIVE, MatchState.FINISHED)
                or msg.center_owner not in (MatchState.CENTER_NEUTRAL, MatchState.CENTER_OWN,
                                            MatchState.CENTER_OPPONENT)
                or not math.isfinite(msg.remaining_seconds) or msg.remaining_seconds < 0.0
                or not 0.0 <= msg.health_percent <= 100.0
                or not math.isfinite(msg.own_control) or not math.isfinite(msg.opponent_control)
                or msg.own_control < 0.0 or msg.opponent_control < 0.0):
            self.get_logger().warn('收到无效比赛状态', throttle_duration_sec=2.0)
            return
        self.state, self.state_stamp = msg, self.now()

    def check_nav_ready(self, now):
        if self.ready_future is not None and self.ready_future.done():
            response = None if self.ready_future.exception() else self.ready_future.result()
            self.nav_ready = bool(response and response.current_state.label == 'active')
            self.ready_future = None
        elif self.ready_future is not None and now - self.ready_request_at > 2.0:
            self.ready_future.cancel()
            self.ready_future = None
            self.nav_ready = False
        if self.ready_future is None and now >= self.ready_check_at:
            self.ready_check_at = now + 1.0
            if not self.lifecycle.service_is_ready():
                self.nav_ready = False
            else:
                self.ready_future = self.lifecycle.call_async(GetState.Request())
                self.ready_request_at = now
        return self.nav_ready and self.navigator.server_is_ready()

    def goal_message(self, pose):
        x, y, yaw = pose
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        return goal

    def fail_target(self, target, now):
        if target is None:
            return
        self.cooldown[target] = now + self.param('retry_cooldown')
        self.get_logger().warn(f'[BT] {target[0].value} 航点 {target[1] + 1} 暂不可达，尝试备选位置')

    def finish_action(self, status, now):
        target = self.active_target
        if target is not None and target[0] == self.mode and not self.cancel_requested:
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.reached_pose = self.destinations[target[0]][target[1]]
                self.reached_at = now
                self.next_index = target[1]
                self.get_logger().info(f'[BT] 已抵达：{self.mode.value}')
            else:
                self.fail_target(target, now)
        self.active_target = None
        self.goal_handle = None
        self.result_future = None
        self.cancel_future = None
        self.cancel_requested = False

    def change_mode(self, mode):
        poses = self.destinations.get(mode, ())
        if self.reached_pose not in poses:
            self.reached_pose = None
            self.reached_at = None
            self.next_index = 0
        else:
            self.next_index = poses.index(self.reached_pose)
        if self.active_target is not None and not self.cancel_requested:
            old_mode, old_index = self.active_target
            old_pose = self.destinations[old_mode][old_index]
            if old_pose in poses:
                # 两个分支目标相同时，保留正在执行的导航。
                self.active_target = mode, poses.index(old_pose)
        self.mode = mode
        self.get_logger().info(f'[BT] 切换：{mode.value}')

    def holding_position(self, now):
        if self.reached_pose is None:
            return False
        try:
            tr = self.buffer.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return True
        if now - Time.from_msg(tr.header.stamp).nanoseconds / 1e9 > 0.5:
            return True
        p = tr.transform.translation
        if math.dist((p.x, p.y), self.reached_pose[:2]) > self.param('hold_position_tolerance'):
            self.reached_pose = None
            self.reached_at = None
            return False
        # 持续争夺时在中央控制区内换位，守点与补给则持续留在已到达的位置。
        if (self.mode in (Mode.CONTEST, Mode.ENDGAME_PUSH) and self.reached_at is not None
                and now - self.reached_at >= self.param('contest_dwell_seconds')):
            self.next_index = (self.next_index + 1) % len(self.destinations[self.mode])
            self.reached_pose = None
            self.reached_at = None
            return False
        return True

    def update_action(self, now):
        if self.send_future is not None and self.send_future.done():
            self.goal_handle = None if self.send_future.exception() else self.send_future.result()
            self.send_future = None
            if self.goal_handle is None or not self.goal_handle.accepted:
                self.finish_action(GoalStatus.STATUS_ABORTED, now)
            else:
                self.result_future = self.goal_handle.get_result_async()
        if self.result_future is not None and self.result_future.done():
            response = None if self.result_future.exception() else self.result_future.result()
            self.finish_action(response.status if response else GoalStatus.STATUS_ABORTED, now)
        if self.cancel_future is not None and self.cancel_future.done():
            response = None if self.cancel_future.exception() else self.cancel_future.result()
            self.cancel_future = None
            if response and response.goals_canceling:
                self.cancel_retry_at = math.inf
            else:
                self.cancel_retry_at = now + 0.5

    def tick(self):
        now = self.now()
        state = self.state if now - self.state_stamp <= self.param('match_state_timeout') else None
        mode = self.policy.select(state, now) if self.check_nav_ready(now) else Mode.WAIT_NAV
        if mode != self.mode:
            self.change_mode(mode)
        self.mode_pub.publish(String(data=mode.name))
        self.update_action(now)

        # 高优先级分支在任何时刻可抢占。等待旧 action 确认退出后再发新目标，
        # 避免与穿洞代理的单目标控制权冲突。
        if self.active_target is not None:
            if self.active_target[0] != mode or self.cancel_requested:
                if not self.cancel_requested:
                    self.cancel_requested = True
                    self.cancel_retry_at = now
                if (self.goal_handle is not None and self.cancel_future is None
                        and now >= self.cancel_retry_at):
                    self.cancel_future = self.goal_handle.cancel_goal_async()
                    self.cancel_retry_at = now + 0.5
            return
        if mode not in self.destinations or self.holding_position(now):
            return
        poses = self.destinations[mode]
        for offset in range(len(poses)):
            index = (self.next_index + offset) % len(poses)
            pose = poses[index]
            target = (mode, index)
            if now < self.cooldown.get(target, -math.inf):
                continue
            self.active_target = target
            self.send_future = self.navigator.send_goal_async(self.goal_message(pose))
            self.get_logger().info(f'[BT] {mode.value}，目标 ({pose[0]:.2f}, {pose[1]:.2f})')
            break

    def stop(self):
        if self.goal_handle is not None and self.result_future is not None and not self.result_future.done():
            future = self.goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, future, timeout_sec=1.0)


def main():
    rclpy.init()
    node = MatchDecision()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
