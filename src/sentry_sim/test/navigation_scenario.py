#!/usr/bin/env python3
"""Gazebo 实车导航集成测试。先启动 sim.launch.py patrol:=false。

python3 navigation_scenario.py --scenario all --seed 27
从出生点验证蓝方洞双向通过，随后在车辆行驶途中随机生成其他车辆大小的障碍。
"""
import argparse
import math
import random
import time
import uuid

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from gazebo_msgs.srv import DeleteEntity, SpawnEntity
from geometry_msgs.msg import Twist, TwistStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener


class Scenario(Node):
    def __init__(self, seed):
        super().__init__('navigation_scenario', parameter_overrides=[])
        self.random = random.Random(seed)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.nav = ActionClient(self, NavigateToPose, '/sentry/navigate_to_pose')
        self.spawn = self.create_client(SpawnEntity, '/spawn_entity')
        self.delete = self.create_client(DeleteEntity, '/delete_entity')
        self.navigator_state = self.create_client(GetState, '/sentry/bt_navigator/get_state')
        self.create_subscription(TwistStamped, '/sentry/chassis_feedback',
                                 self.on_velocity, qos_profile_sensor_data)
        self.create_subscription(Twist, '/sentry/cmd_vel', self.on_command, qos_profile_sensor_data)
        self.create_subscription(JointState, '/sentry/joint_states', self.on_joints, 10)
        self.create_subscription(Bool, '/sentry/tunnel_gimbal_hold', self.on_hold, 10)
        self.create_subscription(Path, '/sentry/plan', self.on_plan, 10)
        self.create_subscription(OccupancyGrid, '/sentry/map', self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.speed = self.peak = 0.0
        self.command_peak = 0.0
        self.big_yaw_rate = 0.0
        self.holding = False
        self.test_cmd = self.create_publisher(Twist, '/sentry/cmd_vel', 10)
        self.plan = []
        self.grid = None
        self.created = []

    def on_velocity(self, msg):
        self.speed = math.hypot(msg.twist.linear.x, msg.twist.linear.y)
        self.peak = max(self.peak, self.speed)

    def on_command(self, msg):
        self.command_peak = max(self.command_peak, math.hypot(msg.linear.x, msg.linear.y))

    def on_joints(self, msg):
        if 'bigyawjoint' in msg.name:
            index = msg.name.index('bigyawjoint')
            if index < len(msg.velocity):
                self.big_yaw_rate = msg.velocity[index]

    def on_hold(self, msg):
        self.holding = msg.data

    def on_plan(self, msg):
        self.plan = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def on_map(self, msg):
        self.grid = np.asarray(msg.data).reshape(msg.info.height, msg.info.width)
        self.map_info = msg.info

    def wait_ready(self):
        deadline = time.monotonic() + 90.0
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.navigator_state.service_is_ready() and self.pose() and self.grid is not None:
                future = self.navigator_state.call_async(GetState.Request())
                rclpy.spin_until_future_complete(self, future, timeout_sec=1.0)
                if future.done() and future.result().current_state.label == 'active':
                    return
            time.sleep(0.1)
        raise RuntimeError('等待 Nav2 激活超时')

    def pose(self):
        try:
            p = self.buffer.lookup_transform('map', 'base_link', Time()).transform.translation
            return p.x, p.y
        except TransformException:
            return None

    def free(self, point, radius=0.48):
        if self.grid is None:
            return False
        info = self.map_info
        col = int((point[0] - info.origin.position.x) / info.resolution)
        row = int((point[1] - info.origin.position.y) / info.resolution)
        cells = math.ceil(radius / info.resolution)
        if not (cells <= row < info.height - cells and cells <= col < info.width - cells):
            return False
        return np.all(self.grid[row-cells:row+cells+1, col-cells:col+cells+1] == 0)

    def add_car(self, cur, goal):
        if not self.plan or self.speed < 0.4:
            return False
        closest = min(range(len(self.plan)), key=lambda i: math.dist(cur, self.plan[i]))
        # 突然生成障碍仍应留出可制动距离及 Gazebo 生成模型的延迟。
        # 高速场景在较远位置生成，低速场景则可在更近处切入路线。
        minimum = max(1.6, self.speed * 0.35 + self.speed**2 / 8.0 + 0.75)
        distance = self.random.uniform(minimum, minimum + 0.7)
        candidates = [p for p in self.plan[closest:]
                      if abs(math.dist(cur, p) - distance) < 0.25
                      and math.dist(goal, p) > 1.1 and self.free(p)
                      and all(math.dist(p, xy) > 1.0 for _, xy in self.created)]
        if not candidates:
            return False
        return self.spawn_car(self.random.choice(candidates))

    def spawn_car(self, point, moving=False):
        insertion_speed = self.speed
        name = 'test_vehicle_' + uuid.uuid4().hex[:8]
        request = SpawnEntity.Request()
        request.name = name
        drive = (
            f'<plugin name="planar" filename="libmy_gazebo_ros_planar_move.so">'
            f'<ros><namespace>/{name}</namespace></ros></plugin>' if moving else '')
        request.xml = (f'<sdf version="1.7"><model name="{name}"><static>{str(not moving).lower()}</static>'
                       '<link name="base_link"><gravity>false</gravity>'
                       '<inertial><mass>14</mass><inertia><ixx>0.4</ixx><iyy>0.4</iyy>'
                       '<izz>0.6</izz></inertia></inertial><collision name="collision"><geometry><box>'
                       '<size>0.50 0.50 0.30</size></box></geometry></collision>'
                       '<visual name="visual"><geometry><box><size>0.50 0.50 0.30</size>'
                       f'</box></geometry></visual></link>{drive}</model></sdf>')
        request.initial_pose.position.x, request.initial_pose.position.y = point
        request.initial_pose.position.z = 0.16
        request.initial_pose.orientation.w = 1.0
        request.reference_frame = 'world'
        future = self.spawn.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if future.done() and future.result().success:
            self.created.append((name, point))
            print(f'动态障碍 {name} {point}，插入时实测速度 {insertion_speed:.2f} m/s', flush=True)
            return True
        return False

    def clear_cars(self):
        for name, _ in self.created:
            request = DeleteEntity.Request()
            request.name = name
            future = self.delete.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        self.created.clear()

    def crossing_car(self, direction, visible):
        # 测试车先在中央通道侧方停车，哨兵进入测试段后才实际横穿。
        origin = (6.0 - direction * 1.06, 4.25)
        if not self.spawn_car(origin, moving=True):
            return False
        name = self.created[-1][0]
        publisher = self.create_publisher(Twist, f'/{name}/cmd_vel', 10)
        latest = []

        def on_motion(msg):
            p = msg.pose.pose.position
            latest[:] = [(origin[0] + p.x, origin[1] + p.y)]

        sub = self.create_subscription(Odometry, f'/{name}/chassis_motion', on_motion, 10)
        try:
            # 横穿前停车的对手在场上已存在。另有漏检场景，不特意等待一圈。
            if visible:
                until = self.get_clock().now().nanoseconds / 1e9 + 2.3
                while rclpy.ok() and self.get_clock().now().nanoseconds / 1e9 < until:
                    rclpy.spin_once(self, timeout_sec=0.05)
            return self.go(6.0, 6.65, 0.0, cars=1, crossing=(direction, publisher, latest))
        finally:
            publisher.publish(Twist())
            self.destroy_subscription(sub)
            self.destroy_publisher(publisher)

    def go(self, x, y, yaw, cars=0, cancel_inside=False, block_exit=False, check_corners=False,
           crossing=None):
        start = self.pose()
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        self.peak = 0.0
        self.command_peak = 0.0
        self.plan = []
        future = self.nav.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        if not future.done() or not future.result().accepted:
            print('目标被拒绝', flush=True)
            return False
        handle = future.result()
        result = handle.get_result_async()
        deadline = time.monotonic() + 100
        elapsed = self.get_clock().now().nanoseconds / 1e9
        next_car = elapsed + self.random.uniform(0.10, 0.35)
        next_log = time.monotonic()
        tunnel_speeds = []
        tunnel_yaw_rates = []
        stopped_since = None
        longest_stop = 0.0
        prepared_speed = []
        minimum_car_distance = math.inf
        side_stop_since = None
        longest_side_stop = 0.0
        corner_stop_since = None
        longest_corner_stop = 0.0
        car_started = False
        car_crossed = False
        detour_side = 0
        side_switches = 0
        early_offset = 0.0
        lowest_speed = math.inf
        while rclpy.ok() and not result.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            cur = self.pose()
            now = self.get_clock().now().nanoseconds / 1e9
            if cancel_inside and self.holding and cur and 8.85 <= cur[0] <= 9.15 \
                    and abs(cur[1] - 0.54) < 0.15:
                cancel = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(self, cancel, timeout_sec=5)
                rclpy.spin_until_future_complete(self, result, timeout_sec=5)
                canceled = result.done() and result.result().status == GoalStatus.STATUS_CANCELED
                print(f'洞内取消={canceled}，车位={self.pose()}', flush=True)
                return canceled
            if self.holding:
                prepared_speed.append(self.speed)
                if self.speed < 0.08:
                    if stopped_since is None:
                        stopped_since = now
                    longest_stop = max(longest_stop, now - stopped_since)
                else:
                    stopped_since = None
            else:
                stopped_since = None
            if cur and any(abs(cur[0]-cx) < 0.35 and abs(cur[1]-cy) < 0.15
                           for cx, cy in ((8.5, 0.54), (3.5, 7.46))):
                tunnel_speeds.append(self.speed)
                tunnel_yaw_rates.append(abs(self.big_yaw_rate))
            if block_exit and cur and self.holding and not self.created \
                    and 8.05 <= cur[0] <= 8.45 and abs(cur[1] - 0.54) < 0.15:
                self.spawn_car((9.95, 0.54))
            elif not block_exit and cur and len(self.created) < cars and now >= next_car:
                if self.add_car(cur, (x, y)):
                    next_car = now + self.random.uniform(0.7, 1.4)
            if crossing and cur:
                direction, car_cmd, car_samples = crossing
                car_started |= cur[1] > 2.18 and self.speed > 0.8
                if car_samples and car_started:
                    car_pos = car_samples[-1]
                    car_crossed |= direction * (car_pos[0] - 6.0) > 1.00
                    motion = Twist()
                    if not car_crossed:
                        motion.linear.x = direction * 1.5
                    car_cmd.publish(motion)
                    if 2.18 < cur[1] < 5.0:
                        minimum_car_distance = min(minimum_car_distance, math.dist(cur, car_pos))
                        if math.dist(cur, car_pos) < 2.0:
                            lowest_speed = min(lowest_speed, self.speed)
                        offset = cur[0] - 6.0
                        if direction * (car_pos[0] - 6.0) < 0.0:
                            early_offset = max(early_offset, abs(offset))
                        if abs(offset) >= 0.18:
                            side = 1 if offset > 0 else -1
                            side_switches += int(detour_side != 0 and side != detour_side)
                            detour_side = side
            if cur and self.created and not crossing:
                nearest = min(math.dist(cur, xy) for _, xy in self.created)
                minimum_car_distance = min(minimum_car_distance, nearest)
                if nearest < 1.5 and math.dist(cur, (x, y)) > 0.40 and self.speed < 0.08:
                    if side_stop_since is None:
                        side_stop_since = now
                    longest_side_stop = max(longest_side_stop, now - side_stop_since)
                else:
                    side_stop_since = None
            if check_corners:
                # 排除起步、到点和穿洞过程，只统计静态障碍附近的途中低速停滞。
                if (start and cur and not self.holding and math.dist(cur, start) > 0.8
                        and math.dist(cur, (x, y)) > 0.8 and not self.free(cur, 0.60)
                        and self.speed < 0.25):
                    if corner_stop_since is None:
                        corner_stop_since = now
                    longest_corner_stop = max(longest_corner_stop, now - corner_stop_since)
                else:
                    corner_stop_since = None
            if time.monotonic() >= next_log:
                print(f'目标 ({x:.2f},{y:.2f}) 当前 {cur} 速度 {self.speed:.2f} 峰值 {self.peak:.2f}', flush=True)
                next_log = time.monotonic() + 1.0
        success = result.done() and result.result().status == GoalStatus.STATUS_SUCCEEDED
        if not result.done():
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, cancel, timeout_sec=5)
        print(f'到点={success} 插入={len(self.created)}/{cars} 峰值={self.peak:.2f}m/s '
              f'指令峰值={self.command_peak:.2f}m/s '
              f'仿真耗时={self.get_clock().now().nanoseconds / 1e9-elapsed:.1f}s', flush=True)
        if tunnel_speeds:
            print(f'洞内平均速度={np.mean(tunnel_speeds):.2f}m/s '
                  f'最快={max(tunnel_speeds):.2f}m/s '
                  f'大yaw最大角速度={max(tunnel_yaw_rates):.2f}rad/s', flush=True)
        if prepared_speed:
            print(f'穿洞接管至出洞期间最长低速停顿(<0.08m/s)={longest_stop:.2f}s', flush=True)
        if crossing:
            print(f'横穿完成={car_crossed} 最小中心距={minimum_car_distance:.2f}m '
                  f'到中心线前哨兵横移={early_offset:.2f}m 换边={side_switches} '
                  f'交汇区最低速度={lowest_speed:.2f}m/s', flush=True)
        elif self.created:
            print(f'与插入障碍物的最小中心间距={minimum_car_distance:.2f}m', flush=True)
            print(f'障碍附近最长低速停顿(<0.08m/s)={longest_side_stop:.2f}s', flush=True)
        if check_corners:
            print(f'静态障碍附近最长途中低速(<0.25m/s)={longest_corner_stop:.2f}s', flush=True)
        inserted = len(self.created)
        self.clear_cars()
        crossing_ok = not crossing or (car_crossed and 0.74 <= minimum_car_distance < math.inf
                                       and side_switches == 0)
        return success and inserted == cars and not cancel_inside and longest_corner_stop < 0.8 and crossing_ok

    def perturb_tunnel_yaw(self):
        # 复现此前蓝方洞内 x≈8.93、yaw≈0.26 的停滞姿态。
        # 只在本集成测试明确取消导航之后手动施加短时角速度。
        until = self.get_clock().now().nanoseconds / 1e9 + 0.55
        while self.get_clock().now().nanoseconds / 1e9 < until:
            rclpy.spin_once(self, timeout_sec=0.05)
        cmd = Twist()
        cmd.angular.z = 0.8
        until = self.get_clock().now().nanoseconds / 1e9 + 0.32
        while self.get_clock().now().nanoseconds / 1e9 < until:
            self.test_cmd.publish(cmd)
            rclpy.spin_once(self, timeout_sec=0.02)
        self.test_cmd.publish(Twist())
        until = self.get_clock().now().nanoseconds / 1e9 + 0.15
        while self.get_clock().now().nanoseconds / 1e9 < until:
            rclpy.spin_once(self, timeout_sec=0.02)
        tr = self.buffer.lookup_transform('map', 'base_link', Time()).transform
        q = tr.rotation
        angle = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        print(f'洞内恢复测试姿态：位置={self.pose()}，yaw={angle:.3f}rad，云台保持={self.holding}', flush=True)
        return self.holding


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--scenario', choices=('all', 'tunnel', 'obstacles', 'red', 'approach', 'side', 'resume', 'resume_reverse', 'blocked', 'corners', 'crossing', 'crossing_unseen'), default='all')
    parser.add_argument('--seed', type=int, default=27)
    args = parser.parse_args()
    rclpy.init(args=['--ros-args', '-r', '/tf:=/sentry/tf', '-r', '/tf_static:=/sentry/tf_static',
                     '-p', 'use_sim_time:=true'])
    test = Scenario(args.seed)
    try:
        if not test.nav.wait_for_server(timeout_sec=30) or not test.spawn.wait_for_service(timeout_sec=10):
            raise RuntimeError('仿真导航服务未启动')
        test.wait_ready()
        results = []
        if args.scenario in ('all', 'tunnel'):
            results.append(test.go(7.05, 0.54, math.pi))
            results.append(test.go(10.05, 0.54, 0.0))
        if args.scenario in ('all', 'obstacles'):
            results.append(test.go(9.0, 6.0, 0.0, cars=1))
            results.append(test.go(2.0, 2.0, 0.0, cars=2))
        if args.scenario == 'red':
            results.append(test.go(2.05, 7.46, 0.0))
            results.append(test.go(4.95, 7.46, 0.0))
            results.append(test.go(2.05, 7.46, math.pi))
        if args.scenario == 'approach':
            results.append(test.go(2.0, 2.0, 0.0))
            results.append(test.go(10.05, 3.20, 0.0))
        if args.scenario == 'corners':
            # 复现两处巡逻路线的墙角，正反向及重复运行检查不发生长时间低速。
            for x, y in ((6.0, 6.0), (2.0, 2.0), (6.0, 6.0), (2.0, 2.0),
                         (9.0, 6.0), (10.05, 3.20), (9.0, 6.0)):
                results.append(test.go(x, y, 0.0, check_corners=True))
        if args.scenario in ('crossing', 'crossing_unseen'):
            for direction in (1, -1):
                results.append(test.go(6.0, 1.4, 0.0))
                results.append(test.crossing_car(direction, args.scenario == 'crossing'))
        if args.scenario in ('resume', 'resume_reverse'):
            results.append(test.go(7.05, 0.54, 0.0))
            canceled = test.go(10.05, 0.54, 0.0, cancel_inside=True)
            results.append(canceled)
            if canceled:
                results.append(test.perturb_tunnel_yaw())
                if args.scenario == 'resume':
                    results.append(test.go(9.0, 6.0, 0.0))
                else:
                    results.append(test.go(2.0, 2.0, 0.0))
        if args.scenario == 'blocked':
            results.append(test.go(2.0, 2.0, 0.0))
            results.append(test.go(10.05, 3.20, 0.0, cars=1, block_exit=True))
        if args.scenario == 'side':
            results.append(test.go(9.0, 6.0, 0.0))
            # 障碍在车身左侧，提前等待完整旋转周期再横向/后向平移经过。
            results.append(test.spawn_car((7.5, 6.75)))
            until = test.get_clock().now().nanoseconds / 1e9 + 2.8
            while test.get_clock().now().nanoseconds / 1e9 < until:
                rclpy.spin_once(test, timeout_sec=0.05)
            results.append(test.go(6.0, 6.0, 0.0, cars=1))
        return 0 if all(results) else 1
    finally:
        test.clear_cars()
        test.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
