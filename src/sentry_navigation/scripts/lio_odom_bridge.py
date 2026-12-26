#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# 【属于 LIO 里程计桥接】把 FAST-LIO 的雷达里程计扣掉云台转角，换算成底盘的 /sentry/odom 和 odom->base_link，供全车导航使用。
"""
文件作用：
  把 FAST-LIO 的雷达里程计换算成底盘里程计（云台补偿）：
    1) 订阅 /sentry/Odometry（camera_init -> body，body 与 mid360s 共点）；
    2) 用 TF 查同一时刻的 base_link -> mid360s（含云台实时角度）；
    3) 合成 odom -> base_link，广播 TF 并发布 /sentry/odom；
    4) 首帧底盘姿态定义 odom 原点与坐标轴，显式连接 camera_init；
    5) 使用与 FAST-LIO 相同的固定 IMU-LiDAR 外参，再按关节 TF 换算底盘。
    6) 可选静态 map -> odom 仅供明确给定出生位姿的场景；真机默认不发布。
  /sentry/odom 的速度使用 STM32 或仿真底盘反馈（/sentry/chassis_feedback）。
  仿真可显式启用无噪声累计底盘位移的预测，LIO 提供有限校正；真实配置默认关闭。

命名空间说明：
  本节点在 fastlio.launch.py 的 GroupAction 里启动，节点名是 /sentry/lio_odom_bridge，
  带 /tf -> tf、/tf_static -> tf_static 重映射，所以 TF 监听和广播都在
  /sentry/tf、/sentry/tf_static 上。

用法：
  ros2 launch sentry_navigation fastlio.launch.py use_sim_time:=true
"""

import math
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import (
    Buffer,
    StaticTransformBroadcaster,
    TransformBroadcaster,
    TransformException,
    TransformListener,
)


def quat_mul(a, b):
    """四元数乘法，a、b 顺序为 (x, y, z, w)，返回 a * b。

    对应先做 b 的旋转，再做 a 的旋转。
    """
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ])


def quat_rotate(q, v):
    """用单位四元数旋转向量：v' = q * v * q^-1。"""
    x, y, z, w = q
    qv = np.array([x, y, z])
    t = 2.0 * np.cross(qv, v)
    return v + w * t + np.cross(qv, t)


def rotation_quaternion(values):
    """把 3x3 旋转矩阵（行优先 9 个数）转成四元数 (x, y, z, w)。

    先检查它是不是有限的右手正交矩阵，不是就抛异常，
    防止真机标定文件写错时悄悄算出错误结果。
    """
    R = np.asarray(values, dtype=float).reshape(3, 3)
    if (not np.all(np.isfinite(R)) or not np.allclose(R @ R.T, np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(R), 1., atol=1e-6)):
        raise ValueError('IMU-LiDAR旋转必须为有限的右手正交矩阵')
    # 用 Shepperd 方法从旋转矩阵求四元数：构造对称矩阵 K，取最大特征值对应的特征向量
    x, y, z = R[0, 0], R[1, 1], R[2, 2]
    K = np.array([
        [x-y-z, R[1,0]+R[0,1], R[2,0]+R[0,2], R[2,1]-R[1,2]],
        [R[1,0]+R[0,1], y-x-z, R[2,1]+R[1,2], R[0,2]-R[2,0]],
        [R[2,0]+R[0,2], R[2,1]+R[1,2], z-x-y, R[1,0]-R[0,1]],
        [R[2,1]-R[1,2], R[0,2]-R[2,0], R[1,0]-R[0,1], x+y+z],
    ]) / 3.
    q = np.linalg.eigh(K)[1][:, -1]
    # 统一取 w >= 0 的那一半，避免 q 和 -q 来回跳
    return q if q[3] >= 0 else -q


class LioOdomBridge(Node):
    def __init__(self):
        super().__init__('lio_odom_bridge')

        # ---- 坐标系名（TF 帧名全局唯一，不带命名空间）----
        self.declare_parameter('odom_topic', '/sentry/Odometry')  # FAST-LIO 输出的原始里程计话题
        self.declare_parameter('odom_frame', 'odom')              # 输出里程计的父坐标系
        self.declare_parameter('base_frame', 'base_link')         # 输出里程计的子坐标系（底盘）
        self.declare_parameter('lidar_frame', 'mid360s')          # 雷达所在 link（查云台角用）
        self.declare_parameter('imu_frame', 'mid360s_imu')        # IMU 坐标系名（真机与雷达分开时用）
        self.declare_parameter('input_frame', 'camera_init')      # FAST-LIO 输出的世界坐标系
        self.declare_parameter('input_body_frame', 'body')        # FAST-LIO 输出的载体坐标系（IMU）

        # ---- IMU-LiDAR 外参（由 fastlio.launch.py 从 fastlio yaml 同步过来）----
        self.declare_parameter('lidar_to_imu_translation', [0., 0., 0.])          # 雷达系下 IMU 的位置
        self.declare_parameter('lidar_to_imu_rotation', [1.,0.,0.,0.,1.,0.,0.,0.,1.])  # 雷达系下 IMU 的旋转矩阵

        # ---- map -> odom 静态变换（仿真用）----
        # map_frame 为空表示不发布 map -> odom（真机由定位模块负责）
        self.declare_parameter('map_frame', '')
        # 出生位姿：LIO 启动时 base_link 在 map 中的位置和朝向
        self.declare_parameter('initial_x', 0.0)
        self.declare_parameter('initial_y', 0.0)
        self.declare_parameter('initial_z', 0.0)
        self.declare_parameter('initial_yaw', 0.0)
        self.declare_parameter('fuse_planar_feedback', False)
        self.fuse_planar = self.get_parameter('fuse_planar_feedback').value

        # 读取并缓存参数
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.lidar_frame = self.get_parameter('lidar_frame').value
        self.map_frame = self.get_parameter('map_frame').value
        self.input_frame = self.get_parameter('input_frame').value
        self.input_body_frame = self.get_parameter('input_body_frame').value
        self.imu_frame = self.get_parameter('imu_frame').value
        # 归一化后的 odom 必须和 LIO 原始世界帧不同名，否则 TF 会自己连自己
        if self.input_frame == self.odom_frame:
            raise ValueError('归一化odom与LIO原始世界帧必须使用不同名字')
        # 把外参从参数转成 numpy 形式，并检查合法性
        self.t_il = np.asarray(self.get_parameter('lidar_to_imu_translation').value, dtype=float)
        if self.t_il.shape != (3,) or not np.all(np.isfinite(self.t_il)):
            raise ValueError('IMU-LiDAR平移必须为3个有限值')
        self.q_il = rotation_quaternion(self.get_parameter('lidar_to_imu_rotation').value)

        # TF 缓存：用来查同一时刻的 base_link -> mid360s（含云台实时角度）
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # 发布换算后的底盘里程计 /sentry/odom
        self.pub = self.create_publisher(Odometry, '/sentry/odom', 10)

        # 仿真物理插件与真机 STM32 使用相同的实际底盘速度反馈。
        self.twists = deque(maxlen=100)
        self.twist_received = -math.inf
        self.planar_pose = np.zeros(3)
        self.planar_history = deque(maxlen=150)
        self.planar_correction = np.zeros(3)
        self.create_subscription(TwistStamped, '/sentry/chassis_feedback', self.on_twist, 10)
        if self.fuse_planar:
            self.create_subscription(Odometry, '/sentry/chassis_motion', self.on_chassis_motion, 10)

        # 动态 TF 广播：odom -> base_link（发到 /sentry/tf）
        self.tf_broadcaster = TransformBroadcaster(self)

        # 静态 TF 广播：map -> odom、odom -> camera_init、mid360s -> mid360s_imu
        # 发到 /sentry/tf_static；所有静态变换先攒在 self.static_transforms 里一起发
        self.need_map_odom = bool(self.map_frame)
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)
        self.static_transforms = []
        # 首帧底盘位姿决定的 odom 锚点（q, t），第一帧到达后才设置
        self.world_anchor = None

        # 真机上 IMU 和雷达不在同一个 link 时，补一个 mid360s -> mid360s_imu 的静态 TF。
        # 仿真里两者共点同向（extrinsic 为单位外参），补的是单位变换，不影响结果。
        if self.imu_frame != self.lidar_frame:
            imu = TransformStamped()
            imu.header.frame_id = self.lidar_frame
            imu.child_frame_id = self.imu_frame
            # 反向变换：T_imu_lidar = inverse(T_lidar_imu)
            inverse = np.array([-self.q_il[0], -self.q_il[1], -self.q_il[2], self.q_il[3]])
            offset = -quat_rotate(inverse, self.t_il)
            imu.transform.translation.x, imu.transform.translation.y, imu.transform.translation.z = map(float, offset)
            imu.transform.rotation.x, imu.transform.rotation.y, imu.transform.rotation.z, imu.transform.rotation.w = map(float, inverse)
            self.static_transforms.append(imu)
        if self.static_transforms:
            self.static_tf_broadcaster.sendTransform(self.static_transforms)

        # 订阅 FAST-LIO 原始里程计 /sentry/Odometry
        self.sub = self.create_subscription(
            Odometry, self.get_parameter('odom_topic').value, self.on_odom, 10
        )
        # 收到的里程计先排队，等对应时刻的 TF 到齐再处理（最多存 20 帧）
        self.pending = deque(maxlen=20)
        # 每 20 ms 处理一次队列（50 Hz）
        self.timer = self.create_timer(0.02, self.process_pending)
        # 是否已经成功发布过第一帧（用来只打印一次“已开始发布”）
        self.started = False

        self.get_logger().info(
            'lio_odom_bridge 启动：广播 %s -> %s'
            % (self.odom_frame, self.base_frame)
        )

    def on_twist(self, msg):
        """收到底盘速度反馈时缓存起来，供 odom.twist 使用。"""
        velocity = msg.twist
        values = (velocity.linear.x, velocity.linear.y, velocity.angular.z)
        # frame_id 必须是 base_link，数值必须有限
        if msg.header.frame_id != self.base_frame or not all(math.isfinite(v) for v in values):
            return
        # 时间倒退的旧消息直接忽略
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if self.twists and stamp < self.twists[-1][0]:
            return
        self.twists.append((stamp, msg.twist))
        self.twist_received = time.monotonic()

    def on_chassis_motion(self, msg):
        """仿真底盘累计相对位移；即使 DDS 丢失单帧反馈也不会丢失增量。"""
        if not self.started or msg.header.frame_id != 'chassis_odom':
            return
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if self.planar_history and stamp <= self.planar_history[-1][0]:
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        self.planar_pose = np.array([p.x, p.y, yaw])
        self.planar_history.append((stamp, self.planar_pose.copy()))
        x, y, yaw = self.planar_pose + self.planar_correction
        position = np.array([x, y, 0.0])
        rotation = np.array([0.0, 0.0, math.sin(yaw/2), math.cos(yaw/2)])
        self.publish_pose(rotation, position, msg.header.stamp, msg.twist.twist)

    def correct_planar_pose(self, rotation, position, stamp):
        """只用与车轮预测一致的 LIO 修正，拒绝洞内或碰撞后的突变。"""
        if not self.planar_history:
            return
        stamp_ns = Time.from_msg(stamp).nanoseconds
        observed_stamp, predicted = min(
            self.planar_history, key=lambda item: abs(item[0] - stamp_ns))
        if abs(observed_stamp - stamp_ns) > 100_000_000:
            return
        x, y, z, w = rotation
        yaw = math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
        delta = np.array([position[0] - predicted[0], position[1] - predicted[1],
                          math.atan2(math.sin(yaw - predicted[2]), math.cos(yaw - predicted[2]))])
        if (np.linalg.norm(delta[:2]) > 0.18 or abs(delta[2]) > 0.16
                or abs(position[2]) > 0.12 or math.hypot(x, y) > 0.10):
            self.get_logger().warn('LIO 与实际底盘运动不一致，使用平面速度预测',
                                   throttle_duration_sec=3.0)
            return
        correction = 0.96 * self.planar_correction + 0.04 * delta
        # 仿真累计位移无编码器漂移；限定 LIO 的补偿量，避免在仅有
        # 0.125m 侧向余量的洞内产生虚假的横向误差。
        self.planar_correction = np.clip(correction, [-0.025, -0.025, -0.02],
                                         [0.025, 0.025, 0.02])

    def on_odom(self, msg):
        """收到 FAST-LIO 里程计：先检查坐标系，再放进等待队列。"""
        # FAST-LIO 的 Odometry 必须是 camera_init -> body，否则丢弃
        if msg.header.frame_id != self.input_frame or msg.child_frame_id != self.input_body_frame:
            self.get_logger().warn('LIO输入坐标系不符，丢弃', throttle_duration_sec=5.)
            return
        self.pending.append(msg)

    def process_pending(self):
        """定时处理队列：给每帧里程计配上同一时刻的 base_link -> mid360s TF。"""
        while self.pending:
            msg = self.pending[0]
            stamp = Time.from_msg(msg.header.stamp)
            try:
                # 关键：用点云/里程计自己的时间戳查 TF，而不是最新 TF。
                # 云台 3 rad/s 时，100 ms 就差 17°，用最新 TF 会把角度补歪。
                tr = self.tf_buffer.lookup_transform(self.base_frame, self.lidar_frame, stamp)
            except TransformException as exc:
                # 等关节反馈覆盖同一采样时刻，避免用当前角度补偿历史里程计。
                self.get_logger().warn(
                    '等待 %s -> %s 的同时间 TF: %s'
                    % (self.base_frame, self.lidar_frame, exc),
                    throttle_duration_sec=5.0)
                # 超过 1 秒还查不到就丢掉这一帧，避免队列堵死
                if (self.get_clock().now() - stamp).nanoseconds > 1_000_000_000:
                    self.pending.popleft()
                    continue
                return
            self.pending.popleft()
            self.publish_odom(msg, tr)

    def publish_odom(self, msg, tr):
        """把一帧 FAST-LIO 里程计换算成底盘里程计，发 TF 和 /sentry/odom。"""
        stamp = msg.header.stamp
        # 输入：IMU(body) 在 camera_init 下的位姿
        p_in = msg.pose.pose.position
        o_in = msg.pose.pose.orientation
        # 关节 TF：mid360s 在 base_link 下的位姿（含云台实时转角）
        t_bm = tr.transform.translation
        o_bm = tr.transform.rotation

        # T_world_base = T_world_IMU * T_IMU_LiDAR * inverse(T_base_LiDAR)。
        # FAST-LIO 的 body 是 IMU 原点，真机不能当作 LiDAR 共点。
        # 第 1 步：T_world_lidar = T_world_IMU * T_IMU_LiDAR（旋转部分）
        q_in = np.array([o_in.x, o_in.y, o_in.z, o_in.w])
        q_bm = np.array([o_bm.x, o_bm.y, o_bm.z, o_bm.w])
        norm = np.linalg.norm(q_in)
        if not np.isfinite(norm) or norm < 1e-12:
            return
        q_in /= norm
        q_lidar = quat_mul(q_in, self.q_il)
        # 第 2 步：乘上 inverse(T_base_lidar) 的旋转，把云台转角扣掉
        q_out = quat_mul(
            q_lidar, np.array([-q_bm[0], -q_bm[1], -q_bm[2], q_bm[3]]))
        q_out /= np.linalg.norm(q_out)

        # 平移部分：先把 IMU 原点移到雷达原点，再减去 base_link 到雷达的平移（旋转到世界系）
        t_in = np.array([p_in.x, p_in.y, p_in.z]) + quat_rotate(q_in, self.t_il)
        if not np.all(np.isfinite(t_in)):
            return
        t_out = t_in - quat_rotate(
            q_out, np.array([t_bm.x, t_bm.y, t_bm.z]))

        # 第一帧到达：以当前底盘位姿作为 odom 原点（让 odom 首帧为单位变换），
        # 同时发布静态 TF odom -> camera_init，把 FAST-LIO 的 TF 树接到 odom 下。
        if self.world_anchor is None:
            inverse = np.array([-q_out[0], -q_out[1], -q_out[2], q_out[3]])
            self.world_anchor = (inverse, -quat_rotate(inverse, t_out))
            alias = TransformStamped()
            alias.header.frame_id = self.odom_frame
            alias.child_frame_id = self.input_frame
            alias.transform.translation.x, alias.transform.translation.y, alias.transform.translation.z = map(float, self.world_anchor[1])
            alias.transform.rotation.x, alias.transform.rotation.y, alias.transform.rotation.z, alias.transform.rotation.w = map(float, inverse)
            self.static_transforms.append(alias)
            self.static_tf_broadcaster.sendTransform(self.static_transforms)
        # 把当前位姿从“camera_init 世界系”变换到“odom 系”
        q_anchor, t_anchor = self.world_anchor
        t_out = quat_rotate(q_anchor, t_out) + t_anchor
        q_out = quat_mul(q_anchor, q_out)

        # odom 首帧与底盘对齐；真机 map -> odom 由独立地图定位提供。
        if self.need_map_odom:
            self.publish_map_odom(q_out, t_out)

        if self.fuse_planar and self.started and self.planar_history:
            self.correct_planar_pose(q_out, t_out, stamp)
            return
        self.publish_pose(q_out, t_out, stamp)

    def publish_pose(self, q_out, t_out, stamp, measured_twist=None):
        # 广播动态 TF：odom -> base_link（发到 /sentry/tf）
        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = self.odom_frame
        tf_msg.child_frame_id = self.base_frame
        tf_msg.transform.translation.x = float(t_out[0])
        tf_msg.transform.translation.y = float(t_out[1])
        tf_msg.transform.translation.z = float(t_out[2])
        tf_msg.transform.rotation.x = float(q_out[0])
        tf_msg.transform.rotation.y = float(q_out[1])
        tf_msg.transform.rotation.z = float(q_out[2])
        tf_msg.transform.rotation.w = float(q_out[3])
        self.tf_broadcaster.sendTransform(tf_msg)

        # 发布 /sentry/odom 消息（位姿 + 可选底盘速度）
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = float(t_out[0])
        odom.pose.pose.position.y = float(t_out[1])
        odom.pose.pose.position.z = float(t_out[2])
        odom.pose.pose.orientation.x = float(q_out[0])
        odom.pose.pose.orientation.y = float(q_out[1])
        odom.pose.pose.orientation.z = float(q_out[2])
        odom.pose.pose.orientation.w = float(q_out[3])
        # Nav2 需要底盘实际速度。缺失时不把旋转雷达 IMU 速度当作底盘速度。
        # 只在 0.2 秒内收到过 chassis_feedback 且时间戳相差 0.1 秒内才填 twist。
        if measured_twist is not None:
            odom.twist.twist = measured_twist
        elif self.twists and time.monotonic() - self.twist_received <= 0.3:
            # LIO 的发布会比实际底盘反馈晚一到数帧，按里程计的采样时间配对。
            stamp_ns = Time.from_msg(stamp).nanoseconds
            feedback_stamp, feedback = min(self.twists, key=lambda entry: abs(entry[0] - stamp_ns))
            if abs(feedback_stamp - stamp_ns) <= 100_000_000:
                odom.twist.twist = feedback
        # 尚未标定速度协方差；当前仅供 Nav2 读取值，不供状态估计融合。
        for index in range(6):
            odom.twist.covariance[7*index] = 1e6
        self.pub.publish(odom)

        # 第一次成功发布时打一条日志，方便验收时等待
        if not self.started:
            self.started = True
            self.get_logger().info(
                '已开始发布 %s -> %s（已做云台补偿）'
                % (self.odom_frame, self.base_frame)
            )

    def publish_map_odom(self, q_odom_base, t_odom_base):
        """按出生位姿发布一次 map -> odom。

        T_map_odom = T_map_base_spawn * T_odom_base^-1，
        和合成 odom->base 用的是同一套四元数公式。
        """
        self.need_map_odom = False   # 只发一次

        # 出生朝向：只绕 Z 轴转 yaw，所以四元数是 (0, 0, sin(yaw/2), cos(yaw/2))
        yaw = self.get_parameter('initial_yaw').value
        q_map_base = np.array([
            0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)])
        # 旋转部分：T_map_base_spawn * inverse(T_odom_base)
        q_map_odom = quat_mul(
            q_map_base,
            np.array([-q_odom_base[0], -q_odom_base[1],
                      -q_odom_base[2], q_odom_base[3]]))
        q_map_odom /= np.linalg.norm(q_map_odom)

        # 平移部分：t_map_odom = t_map_base - R_map_odom * t_odom_base
        t_map_base = np.array([
            self.get_parameter('initial_x').value,
            self.get_parameter('initial_y').value,
            self.get_parameter('initial_z').value,
        ])
        t_map_odom = t_map_base - quat_rotate(q_map_odom, t_odom_base)

        # 用静态 TF 广播 map -> odom（发到 /sentry/tf_static）
        tf_msg = TransformStamped()
        tf_msg.header.stamp = self.get_clock().now().to_msg()
        tf_msg.header.frame_id = self.map_frame
        tf_msg.child_frame_id = self.odom_frame
        tf_msg.transform.translation.x = float(t_map_odom[0])
        tf_msg.transform.translation.y = float(t_map_odom[1])
        tf_msg.transform.translation.z = float(t_map_odom[2])
        tf_msg.transform.rotation.x = float(q_map_odom[0])
        tf_msg.transform.rotation.y = float(q_map_odom[1])
        tf_msg.transform.rotation.z = float(q_map_odom[2])
        tf_msg.transform.rotation.w = float(q_map_odom[3])
        self.static_transforms.append(tf_msg)
        self.static_tf_broadcaster.sendTransform(self.static_transforms)

        self.get_logger().info(
            '已发布 %s -> %s（出生位姿 %.2f, %.2f, %.3f, yaw %.3f）'
            % (self.map_frame, self.odom_frame,
               t_map_base[0], t_map_base[1], t_map_base[2], yaw))


def main():
    rclpy.init()
    node = LioOdomBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
