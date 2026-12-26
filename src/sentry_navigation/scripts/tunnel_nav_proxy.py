#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""全向导航入口及隧道穿越控制。

普通目标交给 Nav2，穿洞路线由全局路径长度选择。接近洞口时准备云台和
车体航向，进入后使用实际底盘速度和近距离点云闭环控制，离开屋顶后立即
把原目标交还 Nav2。整个过程中只有本节点向底盘发布速度。
"""
import math
import threading
import time
from dataclasses import dataclass

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from nav_msgs.msg import OccupancyGrid, Path
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState, LaserScan
from sentry_interfaces.msg import GimbalCmd
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener
from crossing_avoidance import CrossingAvoidance


@dataclass(frozen=True)
class Tunnel:
    center_x: float
    center_y: float
    name: str

    def mouths(self, start_x, start_yaw):
        direction = 1 if start_x < self.center_x else -1
        return self.mouths_for_direction(direction, start_yaw)

    def mouths_for_direction(self, direction, start_yaw):
        # 全向车可以倒着穿洞，选择距离当前朝向最近的平行方向。
        yaw = 0.0 if abs(wrap(start_yaw)) <= math.pi / 2 else math.pi
        return ((self.center_x - direction * 1.45, self.center_y, yaw),
                (self.center_x + direction * 1.45, self.center_y, yaw))


# 屋顶中心及通道中心线来自场地 DAE 网格，洞宽 0.80m。
TUNNELS = (Tunnel(8.5, 0.54, '蓝方'), Tunnel(3.5, 7.46, '红方'))
HALF_BASE = 0.275
SUPPORT_HALF_LENGTH = 1.0
TUNNEL_HALF_WIDTH = 0.40
ROOF_HALF_LENGTH = 0.175


def tunnel_clear_distance(yaw):
    extent = HALF_BASE * (abs(math.cos(yaw)) + abs(math.sin(yaw)))
    return SUPPORT_HALF_LENGTH + extent + 0.04


def inside_tunnel(pose):
    if pose is None:
        return None
    return next((tunnel for tunnel in TUNNELS
                 if abs(pose[0] - tunnel.center_x) <= tunnel_clear_distance(pose[2])
                 and abs(pose[1] - tunnel.center_y) < TUNNEL_HALF_WIDTH), None)


def tunnel_forward_limit(lateral_error, yaw_error, speed):
    # 方形底盘转过一定角度仍然能通过 0.80m 的通道。
    # 只有实际横向包络逼近侧壁时才停车，否则边走边纠正。
    extent = HALF_BASE * (abs(math.cos(yaw_error)) + abs(math.sin(yaw_error)))
    margin = TUNNEL_HALF_WIDTH - abs(lateral_error) - extent
    if margin <= 0.012:
        return 0.0
    if abs(yaw_error) > 0.16 or abs(lateral_error) > 0.075:
        return min(speed, max(0.25, 8.0 * margin))
    # 高速通过时只在横向净空充足的区域保持巡航，偏离中线时连续减速。
    return min(speed, max(0.25, speed * (margin - 0.012) / (0.085 - 0.012)))


def braking_speed(gap, reaction_time, deceleration):
    # v * reaction_time + v² / (2 * deceleration) <= 可用制动距离。
    reaction = reaction_time * deceleration
    return math.sqrt(reaction**2 + 2.0 * deceleration * max(0.0, gap)) - reaction


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


def bounded(value, limit):
    return max(-limit, min(limit, value))


def path_length(path):
    points = [p.pose.position for p in path.poses]
    return sum(math.hypot(a.x - b.x, a.y - b.y)
               for a, b in zip(points, points[1:]))


class TunnelNavProxy(Node):
    def __init__(self):
        super().__init__('tunnel_nav_proxy')
        self.cbg = ReentrantCallbackGroup()
        self.simulated = self.get_parameter('use_sim_time').value
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)

        self.nav_client = ActionClient(
            self, NavigateToPose, 'navigate_to_pose_internal', callback_group=self.cbg)
        self.plan_client = ActionClient(
            self, ComputePathToPose, 'compute_path_to_pose', callback_group=self.cbg)
        self.goal_lock = threading.Lock()
        self.busy = False
        self.routing = False
        self.servers = [
            ActionServer(self, NavigateToPose, name, execute_callback=self.execute,
                         goal_callback=self.accept_goal, cancel_callback=self.cancel_goal,
                         callback_group=self.cbg)
            for name in ('navigate_to_pose', 'navigate_to_pose_vt')
        ]

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.gimbal_pub = self.create_publisher(GimbalCmd, 'cmd_gimbal', 10)
        self.hold_pub = self.create_publisher(Bool, 'tunnel_gimbal_hold', 10)
        self.nav_cmd = Twist()
        self.published_motion = False
        self.nav_stamp = -math.inf
        self.tunnel_cmd = Twist()
        self.tunnel_stamp = -math.inf
        self.exit_blend = None
        self.crossing = False
        self.preparing = False
        self.feedback = None
        self.feedback_stamp = -math.inf
        self.near_points = np.empty((0, 2))
        self.near_stamp = -math.inf
        self.near_time = None
        self.traffic_scan = (None, np.empty((0, 2)))
        self.obstacle_points = np.empty((0, 2))
        self.obstacle_stamp = -math.inf
        self.obstacle_time = None
        self.static_points = np.empty((0, 2))
        self.traffic_map = None
        self.cost_points = np.empty((0, 2))
        self.cost_stamp = -math.inf
        self.path_points = np.empty((0, 2))
        self.path_stamp = -math.inf
        self.stall_since = None
        self.recovery_until = -math.inf
        self.recovery_heading = 0.0
        self.pitch = None
        self.big_yaw = None
        self.hold_yaw = 0.0
        self.create_subscription(Twist, 'cmd_vel_nav_smoothed', self.on_nav_cmd, 10)
        self.create_subscription(TwistStamped, 'chassis_feedback', self.on_feedback, 10)
        self.create_subscription(LaserScan, 'near_scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'traffic_scan', self.on_traffic_scan, qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan_obstacles', self.on_obstacles, qos_profile_sensor_data)
        self.create_subscription(JointState, 'joint_states', self.on_joints, 10)
        self.create_subscription(OccupancyGrid, 'map', self.on_static_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(OccupancyGrid, 'global_costmap/costmap', self.on_costmap, 10)
        self.create_subscription(Path, 'plan', self.on_path, 10)
        self.create_timer(1.0 / 30.0, self.publish_cmd)
        self.create_timer(0.1, self.prepare_gimbal)
        self.declare_parameter('cross_speed', 3.2)
        self.declare_parameter('approach_speed', 2.65)
        self.declare_parameter('cross_acceleration', 6.0)
        self.declare_parameter('cross_obstacle_distance', 0.90)
        self.declare_parameter('cross_obstacle_lookahead', 3.8)
        self.declare_parameter('gimbal_prepare_distance', 3.3)
        self.declare_parameter('cross_exit_runout', 0.35)
        self.declare_parameter('cross_handoff_timeout', 1.0)
        self.declare_parameter('cross_exit_blend_sec', 0.20)
        self.declare_parameter('max_speed', 3.2)
        self.declare_parameter('braking_reaction_time', 0.45)
        self.declare_parameter('braking_deceleration', 4.0)
        self.declare_parameter('cross_timeout', 15.0)
        self.declare_parameter('cross_stall_timeout', 1.8)
        self.declare_parameter('approach_timeout', 35.0)
        self.declare_parameter('traffic_prediction_sec', 1.35)
        self.declare_parameter('traffic_pass_margin', 0.82)
        self.declare_parameter('traffic_pass_offset', 0.52)
        self.declare_parameter('traffic_pass_timeout', 5.0)
        self.traffic = CrossingAvoidance(
            self.get_parameter('traffic_prediction_sec').value,
            self.get_parameter('traffic_pass_margin').value,
            self.get_parameter('traffic_pass_offset').value,
            self.get_parameter('traffic_pass_timeout').value)
        self.get_logger().info('全向导航入口就绪 (/sentry/navigate_to_pose)')

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def accept_goal(self, _):
        with self.goal_lock:
            if self.busy:
                return GoalResponse.REJECT
            self.busy = True
            self.routing = True
            self.stall_since = None
            self.recovery_until = -math.inf
        return GoalResponse.ACCEPT

    def cancel_goal(self, _):
        return CancelResponse.ACCEPT

    def on_nav_cmd(self, msg):
        self.nav_cmd = msg
        self.nav_stamp = self.now()

    def on_feedback(self, msg):
        self.feedback = msg.twist
        self.feedback_stamp = self.now()

    @staticmethod
    def scan_points(msg):
        ranges = np.asarray(msg.ranges)
        valid = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max)
        angles = msg.angle_min + np.arange(ranges.size)[valid] * msg.angle_increment
        return np.column_stack((ranges[valid] * np.cos(angles), ranges[valid] * np.sin(angles)))

    def on_scan(self, msg):
        self.near_points = self.scan_points(msg)
        self.near_time = Time.from_msg(msg.header.stamp)
        self.near_stamp = self.near_time.nanoseconds / 1e9

    def on_obstacles(self, msg):
        self.obstacle_points = self.scan_points(msg)
        self.obstacle_time = Time.from_msg(msg.header.stamp)
        self.obstacle_stamp = self.obstacle_time.nanoseconds / 1e9

    def on_traffic_scan(self, msg):
        self.traffic_scan = Time.from_msg(msg.header.stamp), self.scan_points(msg)

    def current_scan(self, points, stamp):
        if stamp is None or not len(points):
            return np.empty((0, 2))
        try:
            tr = self.buf.lookup_transform_full(
                'base_link', Time(), 'base_link', stamp, 'odom').transform
        except TransformException:
            return np.empty((0, 2))
        yaw = yaw_of(tr.rotation)
        c, s = math.cos(yaw), math.sin(yaw)
        return points @ np.array([[c, s], [-s, c]]) + [tr.translation.x, tr.translation.y]

    @staticmethod
    def occupied_points(msg):
        grid = np.asarray(msg.data).reshape(msg.info.height, msg.info.width)
        row, col = np.nonzero(grid == 100)
        res = msg.info.resolution
        local = np.column_stack(((col + 0.5) * res, (row + 0.5) * res))
        origin = msg.info.origin
        yaw = yaw_of(origin.orientation)
        c, s = math.cos(yaw), math.sin(yaw)
        rotation = np.array([[c, -s], [s, c]])
        return local @ rotation.T + [origin.position.x, origin.position.y]

    def on_static_map(self, msg):
        self.static_points = self.occupied_points(msg)
        resolution = msg.info.resolution
        if resolution <= 0.0:
            return
        grid = np.asarray(msg.data).reshape(msg.info.height, msg.info.width) == 100
        cells = math.ceil(0.17 / resolution)
        padded = np.pad(grid, cells)
        walls = grid.copy()
        rows, cols = walls.shape
        for dy in range(-cells, cells + 1):
            for dx in range(-cells, cells + 1):
                if (dx * dx + dy * dy) * resolution**2 <= 0.17**2:
                    walls |= padded[cells + dy:cells + dy + rows, cells + dx:cells + dx + cols]
        origin = msg.info.origin
        yaw = yaw_of(origin.orientation)
        c, s = math.cos(yaw), math.sin(yaw)
        self.traffic_map = walls, np.array([origin.position.x, origin.position.y]), np.array([[c, -s], [s, c]]), resolution

    def movable_returns(self, scan):
        if self.traffic_map is None:
            return np.empty((0, 2))
        walls, origin, rotation, resolution = self.traffic_map
        cols, rows = np.floor((scan - origin) @ rotation / resolution).astype(int).T
        valid = (rows >= 0) & (cols >= 0) & (rows < walls.shape[0]) & (cols < walls.shape[1])
        return scan[valid][~walls[rows[valid], cols[valid]]]

    def on_costmap(self, msg):
        self.cost_points = self.occupied_points(msg)
        self.cost_stamp = self.now()

    def on_path(self, msg):
        self.path_points = np.asarray([(p.pose.position.x, p.pose.position.y)
                                       for p in msg.poses]).reshape(-1, 2)
        self.path_stamp = self.now()

    def local_obstacles(self, cur, now):
        points = []
        if now - self.near_stamp < 0.6:
            points.append(self.current_scan(self.near_points, self.near_time))
        if now - self.obstacle_stamp < 0.6:
            points.append(self.current_scan(self.obstacle_points, self.obstacle_time))
        # 静态地图与动态全局代价地图的致命格子也参与高速制动，
        # 弥补云台遮挡或 Mid360 尚未扫过该方向造成的间歇性盲区。
        if cur is not None:
            source = self.cost_points if now - self.cost_stamp < 0.8 else self.static_points
            delta = source - cur[:2]
            delta = delta[np.max(np.abs(delta), axis=1) < 3.8]
            c, s = math.cos(cur[2]), math.sin(cur[2])
            points.append(delta @ np.array([[c, -s], [s, c]]))
        return np.concatenate(points) if points else np.empty((0, 2))

    @staticmethod
    def clearance(points, dx, dy):
        # 求障碍与沿指令方向平移的方形底盘首次相交的距离。
        # 原先把方形扩成旋转包络，侧面的点会错误拦截平行横移。
        half = HALF_BASE + 0.025
        enter = np.full(len(points), -np.inf)
        leave = np.full(len(points), np.inf)
        valid = np.ones(len(points), dtype=bool)
        for axis, speed in enumerate((dx, dy)):
            coordinate = points[:, axis]
            if abs(speed) < 1e-6:
                valid &= np.abs(coordinate) <= HALF_BASE + 0.01
                continue
            first = (coordinate - half) / speed
            second = (coordinate + half) / speed
            enter = np.maximum(enter, np.minimum(first, second))
            leave = np.minimum(leave, np.maximum(first, second))
            # 已在安全余量内但处于车体侧面的点，沿远离该侧的方向可以退出。
            valid &= ~((np.abs(coordinate) > HALF_BASE) & (coordinate * speed <= 0))
        ahead = valid & (leave > np.maximum(enter, 0.0))
        ahead &= (enter > 0.0) | ((points[:, 0] * dx + points[:, 1] * dy) > 0.0)
        if np.any(ahead):
            return float(np.min(np.maximum(0.0, enter[ahead]))) - 0.06
        return math.inf

    def recovery_command(self, cur, points, now):
        # MPPI 与全局路径可能暂时僵持，利用全向底盘沿安全方向做短距离脱困。
        if cur is None or not self.busy or self.routing or self.crossing:
            self.stall_since = None
            self.recovery_until = -math.inf
            return None
        path = self.path_points
        if len(path) < 2 or math.dist(cur[:2], path[-1]) < 0.40:
            self.stall_since = None
            self.recovery_until = -math.inf
            return None
        speed = math.hypot(self.feedback.linear.x, self.feedback.linear.y) if self.feedback else 0.0
        recovering = now < self.recovery_until
        if now - self.feedback_stamp > 0.4 or (not recovering and speed > 0.18):
            self.stall_since = None
            return None
        # 实测已经贴近障碍时，优先获得离开障碍的空间，再让 Nav2 重规划。
        near = points[np.linalg.norm(points, axis=1) < 0.52]
        path_fresh = now - self.path_stamp <= 1.5
        if not recovering and not path_fresh and not len(near):
            self.stall_since = None
            return None
        if not recovering:
            if self.stall_since is None:
                self.stall_since = now
            if now - self.stall_since < 0.35:
                return None
        if recovering:
            angle = self.recovery_heading - cur[2]
            if self.clearance(points, math.cos(angle), math.sin(angle)) > 0.12:
                cmd = Twist()
                cmd.linear.x = 0.75 * math.cos(angle)
                cmd.linear.y = 0.75 * math.sin(angle)
                return cmd

        distance = np.linalg.norm(path - cur[:2], axis=1)
        closest = int(np.argmin(distance))
        next_points = path[closest:][distance[closest:] > 0.60]
        target = next_points[0] if len(next_points) else path[-1]
        desire = math.atan2(target[1] - cur[1], target[0] - cur[0]) - cur[2]
        best = None
        for angle in np.arange(16) * math.pi / 8:
            dx, dy = math.cos(angle), math.sin(angle)
            gap = self.clearance(points, dx, dy)
            if gap < 0.30:
                continue
            score = math.cos(angle - desire) + 0.4 * min(gap, 1.0)
            if len(near):
                # 选择与近障碍整体远离的方向，避免贴着障碍继续向目标硬挤。
                separation = -float(np.mean(near @ np.array([dx, dy])))
                score += 5.0 * separation
            if best is None or score > best[0]:
                best = score, angle
        self.stall_since = now
        if best is None:
            self.recovery_until = -math.inf
            return None
        self.recovery_heading = wrap(best[1] + cur[2])
        self.recovery_until = now + (0.55 if len(near) else 0.25)
        if not recovering:
            self.get_logger().info('局部控制暂时停滞，沿已规划的安全方向连续移动')
        cmd = Twist()
        cmd.linear.x = 0.75 * math.cos(best[1])
        cmd.linear.y = 0.75 * math.sin(best[1])
        return cmd

    def on_joints(self, msg):
        if 'bigyawjoint' in msg.name:
            index = msg.name.index('bigyawjoint')
            if index < len(msg.position):
                self.big_yaw = msg.position[index]
        if 'pitchjoint' in msg.name:
            index = msg.name.index('pitchjoint')
            if index < len(msg.position):
                self.pitch = msg.position[index]

    def prepare_gimbal(self):
        if self.preparing and not self.busy:
            pose = self.current_pose()
            if pose is not None and inside_tunnel(pose) is None:
                self.preparing = False
        self.hold_pub.publish(Bool(data=self.preparing))
        if self.preparing:
            cmd = GimbalCmd()
            cmd.mode = GimbalCmd.MODE_ABSOLUTE
            cmd.big_yaw = self.hold_yaw
            cmd.pitch = 0.0
            self.gimbal_pub.publish(cmd)

    def set_cross_cmd(self, vx=0.0, vy=0.0, wz=0.0):
        cmd = Twist()
        cmd.linear.x, cmd.linear.y, cmd.angular.z = vx, vy, wz
        self.tunnel_cmd = cmd
        self.tunnel_stamp = self.now()

    def update_traffic(self, now, pose):
        stamp, hits = self.traffic_scan
        if stamp is None:
            return
        seconds = stamp.nanoseconds / 1e9
        if seconds <= self.traffic.last_stamp or not 0.0 <= now - seconds <= 0.30:
            return
        pose = pose if pose is not None else self.current_pose()
        if pose is None:
            return
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        fresh_points = self.current_scan(hits, stamp)
        if len(fresh_points) or not len(hits):
            world_points = fresh_points @ np.array([[c, s], [-s, c]]) + [x, y]
            self.traffic.observe(self.movable_returns(world_points), seconds)

    def traffic_command(self, cmd, pose, points, now):
        if (pose is None or now - self.near_stamp > 0.30 or now - self.feedback_stamp > 0.20
                or len(self.path_points) < 2 or math.dist(pose[:2], self.path_points[-1]) < 0.8):
            self.traffic.maneuver = None
            return None
        x, y, yaw = pose
        position = np.array([x, y])
        c, s = math.cos(yaw), math.sin(yaw)
        to_world = np.array([[c, s], [-s, c]])
        nav = np.array([cmd.linear.x, cmd.linear.y]) @ to_world
        measured = np.array([self.feedback.linear.x, self.feedback.linear.y]) @ to_world
        previous = self.traffic.maneuver
        maneuver = self.traffic.intent(position, nav, now, measured)
        if maneuver is None:
            return None
        if maneuver is not previous:
            self.get_logger().info('检测到来车将横穿路线，提前横移并保持同侧绕行')
        max_speed = self.get_parameter('max_speed').value
        reaction = self.get_parameter('braking_reaction_time').value
        decel = self.get_parameter('braking_deceleration').value

        def limit_velocity(velocity):
            length = float(np.linalg.norm(velocity))
            if length < 0.001:
                return velocity
            direction = (velocity @ to_world.T) / length
            gap = self.clearance(points, *direction)
            return velocity * min(1., max_speed / length, braking_speed(gap, reaction, decel) / length)

        speed = min(max_speed, max(1.8, float(np.linalg.norm(nav))))
        chosen = self.traffic.choose_velocity(position, maneuver, speed, measured, now, limit_velocity)
        chosen = chosen @ to_world.T
        detour = Twist()
        detour.linear.x, detour.linear.y = map(float, chosen)
        detour.angular.z = bounded(cmd.angular.z, 0.35)
        return detour

    def publish_cmd(self):
        now = self.now()
        stamp = self.tunnel_stamp if self.crossing else self.nav_stamp
        source = self.tunnel_cmd if self.crossing else self.nav_cmd
        cmd = Twist()
        if now - stamp <= 0.4 and not self.routing:
            cmd.linear.x = source.linear.x
            cmd.linear.y = source.linear.y
            cmd.angular.z = source.angular.z
        cur = None
        points = np.empty((0, 2))
        if self.exit_blend is not None:
            started, exit_cmd = self.exit_blend
            duration = self.get_parameter('cross_exit_blend_sec').value
            if self.crossing or self.routing or not self.busy or now - started >= duration:
                self.exit_blend = None
            elif now - self.nav_stamp <= 0.4:
                progress = (now - started) / duration
                cmd.linear.x = (1.0 - progress) * exit_cmd.linear.x + progress * cmd.linear.x
                cmd.linear.y = (1.0 - progress) * exit_cmd.linear.y + progress * cmd.linear.y
                cmd.angular.z = (1.0 - progress) * exit_cmd.angular.z + progress * cmd.angular.z
        if not self.crossing:
            cur = self.current_pose() if self.busy else None
            self.update_traffic(now, cur)
            if self.busy:
                points = self.local_obstacles(cur, now)
                traffic = self.traffic_command(cmd, cur, points, now) if not self.routing else None
                if traffic is not None:
                    cmd = traffic
                else:
                    recovery = self.recovery_command(cur, points, now)
                    if recovery is not None:
                        cmd = recovery
        if self.crossing or self.routing or not self.busy:
            self.traffic.reset_pass()
        if not self.busy and not self.crossing:
            self.stall_since = None
            self.recovery_until = -math.inf

        # 对任意平移方向做制动距离检查，末端合速度也受 max_speed 限制。
        # 近处点云不依赖 LIO，车辆突然进入路线时能在下一次扫描后减速。
        speed = math.hypot(cmd.linear.x, cmd.linear.y)
        if speed > 0.001:
            dx, dy = cmd.linear.x / speed, cmd.linear.y / speed
            limit = self.get_parameter('max_speed').value
            if now - self.near_stamp > 0.75:
                limit = 0.0
            elif not self.crossing:
                if not self.busy:
                    points = self.local_obstacles(self.current_pose(), now)
                gap = max(0.0, self.clearance(points, dx, dy))
                # 贴近侧壁时优先平移，避免旋转导致方形底盘的角扫到墙面。
                if len(points) and np.any(np.linalg.norm(points, axis=1) < 0.43):
                    cmd.angular.z = bounded(cmd.angular.z, 0.25)
                # 保留传感器与重规划延迟的制动距离，开阔方向仍可达到最高速度。
                braking_limit = braking_speed(
                    gap, self.get_parameter('braking_reaction_time').value,
                    self.get_parameter('braking_deceleration').value)
                limit = min(limit, braking_limit)
            factor = min(1.0, limit / speed)
            cmd.linear.x *= factor
            cmd.linear.y *= factor
        moving = (abs(cmd.linear.x) + abs(cmd.linear.y) + abs(cmd.angular.z)) > 0.001
        if self.busy or self.crossing or moving or self.published_motion:
            self.cmd_pub.publish(cmd)
        self.published_motion = moving

    def current_pose(self):
        try:
            tr = self.buf.lookup_transform('map', 'base_link', Time())
            if self.now() - Time.from_msg(tr.header.stamp).nanoseconds / 1e9 > 0.5:
                return None
            p = tr.transform.translation
            return p.x, p.y, yaw_of(tr.transform.rotation)
        except TransformException:
            return None

    def pose_msg(self, point):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y, yaw = point
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        return pose

    def wait_future(self, future, goal_handle, timeout):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            if goal_handle.is_cancel_requested:
                return None
            time.sleep(0.02)
        if future.done():
            return future.result()
        return None

    def cancel_late_goal(self, future):
        # 发送请求超时/取消时，服务端可能稍后才接受，届时也要回收该目标。
        def cancel_when_accepted(done):
            handle = done.result()
            if handle and handle.accepted:
                handle.cancel_goal_async()
        future.add_done_callback(cancel_when_accepted)

    def request_plan(self, start, end, outer):
        separation = math.hypot(start[0] - end[0], start[1] - end[1])
        if separation < 0.10:
            return separation
        goal = ComputePathToPose.Goal()
        goal.start = self.pose_msg(start)
        goal.goal = self.pose_msg(end)
        goal.use_start = True
        goal.planner_id = 'GridBased'
        future = self.plan_client.send_goal_async(goal)
        handle = self.wait_future(future, outer, 2.0)
        if handle is None:
            self.cancel_late_goal(future)
            return math.inf
        if not handle.accepted:
            return math.inf
        result = self.wait_future(handle.get_result_async(), outer, 3.0)
        if result is None:
            handle.cancel_goal_async()
            return math.inf
        if result.status != GoalStatus.STATUS_SUCCEEDED or not result.result.path.poses:
            return math.inf
        return path_length(result.result.path)

    def select_route(self, start, goal, outer):
        candidates = []
        for tunnel in TUNNELS:
            # 只有起终点位于屋顶两侧，才考虑这个通道。
            if (start[0] - tunnel.center_x) * (goal[0] - tunnel.center_x) >= 0:
                continue
            if min(abs(start[1] - tunnel.center_y), abs(goal[1] - tunnel.center_y)) > 2.0:
                continue
            entry, exit_ = tunnel.mouths(start[0], start[2])
            if min(abs(start[0] - tunnel.center_x), abs(goal[0] - tunnel.center_x)) < 0.45:
                continue
            candidates.append((tunnel, entry, exit_))
        if not candidates or not self.plan_client.wait_for_server(timeout_sec=2.0):
            return None

        best_cost = self.request_plan(start, goal, outer)
        route = None
        for tunnel, entry, exit_ in candidates:
            before = self.request_plan(start, entry, outer)
            after = self.request_plan(exit_, goal, outer)
            cost = before + after + abs(exit_[0] - entry[0]) + 0.25
            if cost < best_cost:
                best_cost, route = cost, (tunnel, entry, exit_)
        return route

    def send_nav_async(self, pose, tree, outer):
        goal = NavigateToPose.Goal()
        goal.pose, goal.behavior_tree = pose, tree
        return self.nav_client.send_goal_async(
            goal, feedback_callback=lambda msg: outer.publish_feedback(msg.feedback))

    def start_nav(self, pose, tree, outer):
        if not self.nav_client.wait_for_server(timeout_sec=5.0):
            return None
        future = self.send_nav_async(pose, tree, outer)
        handle = self.wait_future(future, outer, 5.0)
        if handle is None:
            self.cancel_late_goal(future)
            return None
        return handle if handle.accepted else None

    def cancel_nav(self, handle, result):
        handle.cancel_goal_async()
        # 等原控制器退出，避免后续目标被旧目标取消。穿洞速度使用独立通道。
        deadline = time.monotonic() + 5.0
        while rclpy.ok() and not result.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        return result.done()

    def follow_nav(self, handle, outer):
        if handle is None:
            return False
        result = handle.get_result_async()
        while rclpy.ok() and not result.done():
            if outer.is_cancel_requested:
                self.cancel_nav(handle, result)
                return False
            time.sleep(0.03)
        return result.done() and result.result().status == GoalStatus.STATUS_SUCCEEDED

    def can_takeover(self, cur, entry, tunnel):
        if cur is None or abs(cur[0] - tunnel.center_x) < SUPPORT_HALF_LENGTH:
            return False
        if abs(cur[0] - tunnel.center_x) < SUPPORT_HALF_LENGTH + HALF_BASE + 0.08 \
                and (abs(cur[1] - entry[1]) > 0.055 or abs(wrap(cur[2] - entry[2])) > 0.15):
            return False
        delta = np.asarray(entry[:2]) - cur[:2]
        distance = float(np.linalg.norm(delta))
        if distance > 1.8:
            return False
        if distance < 0.16:
            return True
        c, s = math.cos(cur[2]), math.sin(cur[2])
        local = delta @ np.array([[c, -s], [s, c]]) / distance
        points = self.local_obstacles(cur, self.now())
        return self.clearance(points, *local) >= distance - 0.12

    def prepare_for_entry(self, cur, entry):
        if self.preparing or cur is None:
            return
        distance = math.dist(cur[:2], entry[:2])
        if distance > self.get_parameter('gimbal_prepare_distance').value:
            return
        if distance < 0.8 and self.big_yaw is not None:
            # 近洞口直接反向穿越时，两种轴向云台姿态都满足净空。
            # 优先保留接近当前的轴向，减少在短距离内转动 180° 的时间。
            alternative = wrap(self.hold_yaw + math.pi)
            if abs(wrap(self.big_yaw - alternative)) < abs(wrap(self.big_yaw - self.hold_yaw)):
                self.hold_yaw = alternative
        self.preparing = True
        self.prepare_gimbal()

    def start_crossing(self, cur, entry):
        self.prepare_for_entry(cur, entry)
        self.preparing = True
        self.prepare_gimbal()
        delta = np.asarray(entry[:2]) - cur[:2]
        distance = float(np.linalg.norm(delta))
        c, s = math.cos(cur[2]), math.sin(cur[2])
        if distance > 0.16:
            velocity = delta / distance * min(
                self.get_parameter('approach_speed').value, max(0.4, distance))
        else:
            # 即使从已到达的洞口开始，也立即生成向通道的前进指令。
            velocity = np.array([self.cross_direction * 0.6, 0.0])
        self.set_cross_cmd(c * velocity[0] + s * velocity[1],
                           -s * velocity[0] + c * velocity[1],
                           bounded(2.5 * wrap(entry[2] - cur[2]), 1.2))
        self.crossing = True

    def approach(self, tunnel, entry, outer):
        cur = self.current_pose()
        self.prepare_for_entry(cur, entry)
        if self.can_takeover(cur, entry, tunnel):
            self.start_crossing(cur, entry)
            return cur, None, None
        handle = self.start_nav(self.pose_msg(entry), '', outer)
        if handle is None:
            return None
        result = handle.get_result_async()
        deadline = self.now() + self.get_parameter('approach_timeout').value
        while rclpy.ok() and not outer.is_cancel_requested and self.now() < deadline:
            cur = self.current_pose()
            self.prepare_for_entry(cur, entry)
            if self.can_takeover(cur, entry, tunnel):
                # 在正常路径仍在运动时接管，随后在外侧同时横移、转向和收云台。
                self.start_crossing(cur, entry)
                handle.cancel_goal_async()
                return cur, handle, result
            if result.done():
                if result.result().status == GoalStatus.STATUS_SUCCEEDED and cur:
                    self.start_crossing(cur, entry)
                    return cur, handle, result
                return None
            time.sleep(0.02)
        self.cancel_nav(handle, result)
        return None

    def cross(self, route, approach, outer):
        tunnel, entry, exit_ = route
        pose, old_handle, old_result = approach
        x, y, yaw = pose
        direction = 1 if exit_[0] > entry[0] else -1
        goal = outer.request.pose.pose.position
        # 后续还有较长路程时，车尾完全离开支撑结构后继续向外推进少许，
        # 给 Nav2 计算下一段路径的时间，同时避免在洞内过早降到接近零速。
        exit_target = exit_[0]
        if outer.request.pose.header.frame_id == 'map' and math.hypot(goal.x - exit_[0], goal.y - exit_[1]) > 0.9:
            exit_target += direction * self.get_parameter('cross_exit_runout').value
        start = last = self.now()
        blocked_since = None
        edge_stamp = -math.inf
        previous_edge = np.empty((0, 2))
        edge_confirmed = False
        retreat = False
        reversals = 0
        progress_x = x
        progress_lateral = abs(tunnel.center_y - y)
        progress_yaw = abs(wrap(entry[2] - yaw))
        progress_time = start
        stall_timeout = self.get_parameter('cross_stall_timeout').value
        stop_distance = self.get_parameter('cross_obstacle_distance').value
        lookahead = self.get_parameter('cross_obstacle_lookahead').value
        reaction_time = self.get_parameter('braking_reaction_time').value
        deceleration = self.get_parameter('braking_deceleration').value
        speed = min(self.get_parameter('cross_speed').value, self.get_parameter('max_speed').value,
                    braking_speed(lookahead - stop_distance, reaction_time, deceleration))
        handoff_timeout = self.get_parameter('cross_handoff_timeout').value
        acceleration = self.get_parameter('cross_acceleration').value
        final_future = None
        final_handle = None
        final_result = None
        final_sent = -math.inf
        last_world_vx = math.cos(yaw) * self.tunnel_cmd.linear.x - math.sin(yaw) * self.tunnel_cmd.linear.y
        self.get_logger().info('%s隧道：进入闭环穿越' % tunnel.name)

        while rclpy.ok() and not outer.is_cancel_requested:
            now = self.now()
            dt = max(0.0, min(0.15, now - last))
            last = now
            timed_out = now - start > self.get_parameter('cross_timeout').value
            if self.feedback is None or now - self.feedback_stamp > 0.35:
                self.set_cross_cmd()
                last_world_vx = 0.0
                progress_time = now
                if timed_out:
                    self.get_logger().warn('穿洞超时：底盘速度反馈长时间不更新')
                    break
                time.sleep(0.02)
                continue

            measured = self.feedback
            c, s = math.cos(yaw), math.sin(yaw)
            x += (c * measured.linear.x - s * measured.linear.y) * dt
            y += (s * measured.linear.x + c * measured.linear.y) * dt
            yaw = wrap(yaw + measured.angular.z * dt)
            # 仿真融合桥接已使用连续的累计底盘位移，避免重复积分导致偏移。
            cur = self.current_pose()
            if self.simulated and cur is not None:
                x, y, yaw = cur
            c, s = math.cos(yaw), math.sin(yaw)
            motion = -direction if retreat else direction
            target_x = entry[0] if retreat else exit_target
            remaining = motion * (target_x - x)
            lateral_error = tunnel.center_y - y
            yaw_error = wrap(entry[2] - yaw)
            if (abs(x - progress_x) >= 0.10
                    or progress_lateral - abs(lateral_error) >= 0.08
                    or progress_yaw - abs(yaw_error) >= 0.15):
                progress_x = x
                progress_lateral = abs(lateral_error)
                progress_yaw = abs(yaw_error)
                progress_time = now

            if retreat and remaining < 0.10 and inside_tunnel((x, y, yaw)) is None:
                self.set_cross_cmd()
                if old_result is not None and not old_result.done():
                    self.cancel_nav(old_handle, old_result)
                self.get_logger().warn('通道受阻，已退出原洞口，改走普通路线')
                return None

            # 对准限制、云台碰顶或底盘接触都可能使实际速度降到零；
            # 这些情况不一定会出现雷达制动日志，也需要主动换向脱困。
            fresh = now - self.near_stamp <= 0.4
            stalled = fresh and remaining > 0.20 and now - progress_time > stall_timeout
            if timed_out or stalled:
                still_inside = inside_tunnel((x, y, yaw)) is not None
                if final_future is None and fresh and reversals < 2 and (
                        still_inside or (not retreat and remaining > 0.20)):
                    retreat = not retreat
                    reversals += 1
                    start = last = progress_time = now
                    progress_x = x
                    progress_lateral = abs(lateral_error)
                    progress_yaw = abs(yaw_error)
                    blocked_since = None
                    self.get_logger().warn(
                        '穿洞%.1fs无有效推进，尝试%s脱困：位置(%.2f, %.2f)，朝向偏差%.2frad'
                        % (stall_timeout if stalled else self.get_parameter('cross_timeout').value,
                           '返回入口' if retreat else '向出口', x, y, yaw_error))
                    continue
                if timed_out or (still_inside and stalled and reversals >= 2):
                    break

            # 车尾离开屋顶且 LIO 位置恢复后即可让 Nav2 计算后半程，
            # 此时保持前进，直到下一段控制器已经发布速度。
            clear = direction * (x - tunnel.center_x) > tunnel_clear_distance(yaw)
            if not retreat and clear and (old_result is None or old_result.done()) and final_future is None \
                    and now - final_sent > 0.5 and cur \
                    and math.hypot(cur[0] - x, cur[1] - y) < 0.5:
                final_sent = now
                final_future = self.send_nav_async(outer.request.pose, outer.request.behavior_tree, outer)
            if final_future is not None and final_future.done() and final_handle is None:
                final_handle = final_future.result()
                if not final_handle.accepted:
                    final_future = None
                    final_handle = None
                else:
                    final_result = final_handle.get_result_async()
            nav_moving = self.nav_stamp > final_sent and (
                math.hypot(self.nav_cmd.linear.x, self.nav_cmd.linear.y) > 0.04
                or abs(self.nav_cmd.angular.z) > 0.08)
            # 目标就在洞口时 Nav2 可能直接完成。出洞后遇到障碍时也应
            # 及时让已接单的 Nav2 接管绕行，避免等待非零指令直至超时。
            if final_handle and clear and (nav_moving or final_result.done()
                                           or now - final_sent >= handoff_timeout):
                if nav_moving and not final_result.done():
                    self.exit_blend = (now, self.tunnel_cmd)
                self.crossing = False
                self.get_logger().info('%s隧道：出洞，连续交还 Nav2' % tunnel.name)
                return final_handle

            # 洞外同步调整横向距离、车体朝向和云台，给对准预留运动距离。
            forward = min(speed, max(0.0, remaining * 3.0))
            aligned = abs(lateral_error) < 0.055 and abs(yaw_error) < 0.15
            entry_distance = -direction * (x - tunnel.center_x)
            aligning = not retreat and entry_distance > SUPPORT_HALF_LENGTH + HALF_BASE
            if aligning:
                forward = min(self.get_parameter('approach_speed').value, max(0.0, remaining * 3.0))
                if not aligned:
                    # 未对准时向入口外侧的中心线汇合，尽量保留纵向速度；
                    # 只在即将碰到侧壁的情况下限制纵向分量。
                    gate_distance = entry_distance - SUPPORT_HALF_LENGTH - HALF_BASE - 0.10
                    forward = min(forward, max(0.0, gate_distance * 1.8))
            else:
                forward = tunnel_forward_limit(lateral_error, yaw_error, forward)
                if reversals:
                    forward = min(forward, 0.65)
                if self.pitch is not None and abs(self.pitch) > 0.035:
                    # 枪口必须提前放平。车已在屋顶下时保持缓慢脱离，
                    # 大 yaw 的角度误差由云台电机继续纠正。
                    distance_to_roof = abs(x - tunnel.center_x) - ROOF_HALF_LENGTH - HALF_BASE
                    if not retreat and 0.0 < entry_distance < 0.8 and distance_to_roof > 0.0:
                        forward = min(forward, max(0.0, 2.0 * distance_to_roof))
                    elif distance_to_roof <= 0.0:
                        forward = min(forward, 0.30)
            gimbal_error = (abs(wrap(self.big_yaw - self.hold_yaw))
                            if self.big_yaw is not None else 0.0)
            roof_clearance = ROOF_HALF_LENGTH + HALF_BASE * (
                abs(math.cos(yaw_error)) + abs(math.sin(yaw_error)))
            if not retreat and gimbal_error > 0.15:
                if entry_distance > roof_clearance:
                    # 从洞口准备阶段一直到车头接近屋顶，根据剩余距离完成云台对准。
                    forward = min(forward, max(0.25, (entry_distance - roof_clearance)
                                                 / (gimbal_error / 3.5 + 0.20)))
                elif abs(x - tunnel.center_x) < roof_clearance:
                    forward = min(forward, 1.0)
            forward = min(forward, max(0.0, motion * last_world_vx) + acceleration * dt)
            world_vx = motion * forward
            world_vy = bounded(2.5 * lateral_error, 1.0 if aligning else 0.4)
            wz = bounded(3.0 * yaw_error, 1.3 if aligning else 0.8)

            # 用独立的近距离扫描检查实际通道，不把洞顶当成堵塞。
            points = self.current_scan(self.near_points, self.near_time)
            if not len(points) and now - self.near_stamp < 0.2:
                points = self.near_points
            # 有回波但无法变换到当前车体系时，制动并等待下一帧。
            fresh = fresh and (len(points) > 0 or len(self.near_points) == 0)
            blocked = not fresh
            if fresh and len(points):
                px = c * points[:, 0] - s * points[:, 1]
                py = s * points[:, 0] + c * points[:, 1]
                ahead = motion * px
                # 通道两侧墙面距中线 0.40m；留出壁面投影误差裕量。
                # 0.58m 检查带覆盖 0.55m 底盘，滤掉侧壁反射的投影误差。
                offset = np.abs(y + py - tunnel.center_y)
                # 高速时上一帧重投影可能落入实体底盘内部（自车或屋顶回波）。
                # 保留底盘表面附近的真实障碍，滤掉明显落在车体内部的投影点。
                outside_chassis = np.max(np.abs(points), axis=1) >= HALF_BASE - 0.02
                in_lane = (offset < 0.29) & outside_chassis
                close = in_lane & (ahead > 0) & (ahead < lookahead)
                core = close & (offset < 0.24)
                edges = close & ~core
                # 靠车体侧缘的单个回波可能是洞壁反射或车身回波。
                # 连续两帧在同一世界位置命中，或同一帧有多个回波，才停车。
                # 中心通道的真实来车仍然可以立即触发制动。
                if self.near_stamp != edge_stamp:
                    edge_points = np.column_stack((x + px[edges], y + py[edges]))
                    edge_confirmed = False
                    if len(edge_points) and len(previous_edge) and self.near_stamp - edge_stamp < 0.25:
                        distance = np.linalg.norm(edge_points[:, None] - previous_edge[None, :], axis=2)
                        edge_confirmed = bool(np.any(distance < 0.07))
                    previous_edge = edge_points
                    edge_stamp = self.near_stamp
                confirmed = core | (edges if np.count_nonzero(edges) >= 3 or edge_confirmed else False)
                if np.any(confirmed):
                    nearest = float(np.min(ahead[confirmed]))
                    blocked = nearest <= stop_distance
                    # 高速巡航提前进入连续制动曲线，保留原来的近距离停车余量。
                    world_vx = bounded(world_vx, braking_speed(nearest - stop_distance,
                                                               reaction_time, deceleration))
                if np.any(edges & ~confirmed):
                    nearest_edge = float(np.min(ahead[edges & ~confirmed]))
                    edge_limit = max(0.7, braking_speed(nearest_edge - stop_distance,
                                                        reaction_time, deceleration))
                    world_vx = bounded(world_vx, edge_limit)
            if aligning and not aligned and cur is not None and not blocked:
                # 洞外横移与转向也必须检查真实扫过的车身范围。
                vx, vy = c * world_vx + s * world_vy, -s * world_vx + c * world_vy
                length = math.hypot(vx, vy)
                if length > 0.001:
                    gap = self.clearance(self.local_obstacles(cur, now), vx / length, vy / length)
                    factor = min(1.0, braking_speed(gap, reaction_time, deceleration) / length)
                    world_vx *= factor
                    world_vy *= factor
            if blocked:
                forward = 0.0
                world_vx = 0.0
                world_vy = 0.0
                wz = 0.0
                if blocked_since is None:
                    blocked_since = now
                    if fresh:
                        hit = int(np.argmin(np.where(confirmed, ahead, np.inf)))
                        self.get_logger().warn(
                            '洞内制动：前方 %.2fm，横向坐标 %.2fm，车位 (%.2f, %.2f)'
                            % (ahead[hit], y + py[hit], x, y))
                    else:
                        self.get_logger().warn('洞内近距离雷达暂时没有新数据')
                # 无推进监控统一决定何时换向；回波失效时等待恢复，
                # 避免在看不清的通道里盲目退行。
                if not fresh:
                    progress_time = now
            else:
                blocked_since = None
            self.set_cross_cmd(c * world_vx + s * world_vy,
                               -s * world_vx + c * world_vy, wz)
            last_world_vx = world_vx
            if clear and remaining < 0.04 and not retreat and final_handle:
                self.crossing = False
                return final_handle
            time.sleep(0.02)

        self.set_cross_cmd()
        if old_result is not None and not old_result.done():
            self.cancel_nav(old_handle, old_result)
        if final_handle:
            if not final_result.done():
                self.cancel_nav(final_handle, final_result)
        elif final_future:
            self.cancel_late_goal(final_future)
        self.get_logger().warn('穿洞失败或取消，停止底盘；当前位置(%.2f, %.2f)，yaw %.2f' % (x, y, yaw))
        return None

    def execute(self, outer):
        success = False
        try:
            goal = outer.request.pose.pose
            cur = self.current_pose()
            route = None
            trapped = inside_tunnel(cur)
            if trapped:
                # 目标在穿洞期间取消或上次穿越超时后，先沿通道出洞。
                goal_x = goal.position.x if outer.request.pose.header.frame_id == 'map' else cur[0]
                direction = 1 if goal_x >= trapped.center_x else -1
                entry, exit_ = trapped.mouths_for_direction(direction, cur[2])
                route = trapped, entry, exit_
                self.get_logger().info('检测到车位于%s隧道内，接管出洞恢复' % trapped.name)
            elif cur and outer.request.pose.header.frame_id == 'map':
                route = self.select_route(cur, (goal.position.x, goal.position.y,
                                                yaw_of(goal.orientation)), outer)
            self.routing = False
            if route and not outer.is_cancel_requested:
                tunnel, entry, exit_ = route
                travel_heading = 0.0 if exit_[0] > entry[0] else math.pi
                self.cross_direction = 1 if exit_[0] > entry[0] else -1
                if trapped:
                    # 已在洞内时即使下一目标要求反向出洞，也保留已经收好的
                    # 云台朝向，避免在狭小净空内重新转动180度。
                    if not self.preparing:
                        angle = self.big_yaw if self.big_yaw is not None else 0.0
                        self.hold_yaw = 0.0 if abs(wrap(angle)) <= math.pi / 2 else math.pi
                else:
                    self.hold_yaw = wrap(travel_heading - entry[2])
                self.get_logger().info('选择%s隧道，提前准备云台和车体航向' % tunnel.name)
                if trapped:
                    self.preparing = True
                    self.prepare_gimbal()
                    self.set_cross_cmd()
                    self.crossing = True
                    approach = cur, None, None
                else:
                    approach = self.approach(tunnel, entry, outer)
                if approach:
                    resumed = self.cross(route, approach, outer)
                    self.crossing = False
                    pose = self.current_pose()
                    if pose is not None and inside_tunnel(pose) is None:
                        self.preparing = False
                    if resumed:
                        success = self.follow_nav(resumed, outer)
                    elif not outer.is_cancel_requested:
                        cur = self.current_pose()
                        if cur and inside_tunnel(cur) is None:
                            success = self.follow_nav(self.start_nav(outer.request.pose,
                                                      outer.request.behavior_tree, outer), outer)
                elif not outer.is_cancel_requested:
                    self.preparing = False
                    success = self.follow_nav(self.start_nav(outer.request.pose,
                                              outer.request.behavior_tree, outer), outer)
            elif not outer.is_cancel_requested:
                success = self.follow_nav(self.start_nav(outer.request.pose,
                                          outer.request.behavior_tree, outer), outer)
        except Exception as error:
            self.get_logger().error('导航代理异常: %s' % error)
        finally:
            self.routing = False
            pose = self.current_pose()
            self.preparing = bool(inside_tunnel(pose) or (pose is None and self.preparing))
            self.prepare_gimbal()
            self.set_cross_cmd()
            self.crossing = False
            with self.goal_lock:
                self.busy = False
        if outer.is_cancel_requested:
            outer.canceled()
        elif success:
            outer.succeed()
        else:
            outer.abort()
        return NavigateToPose.Result()


def main():
    rclpy.init()
    node = TunnelNavProxy()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
