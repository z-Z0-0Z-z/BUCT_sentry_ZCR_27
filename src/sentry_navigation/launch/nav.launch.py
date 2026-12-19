#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
文件来源：本项目编写，参照 ZCR_27_sentry 的 nav.launch.py。
文件作用：
  仿真/真机共用的导航启动。本块只有 Mid-360 点云累积 -> /sentry/scan，
  所有节点统一放进 /sentry 命名空间（北极熊方案）。
  第 5 块在这里继续加 Nav2（传 namespace='sentry'、use_namespace='true'）、
  生命周期启动和巡逻。

调用方：
  仿真：sentry_sim/launch/sim.launch.py 在机器人生成后 include 本文件

用法：
  ros2 launch sentry_navigation nav.launch.py use_sim_time:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap


def generate_launch_description():
    pkg_share = get_package_share_directory('sentry_navigation')

    use_sim_time = LaunchConfiguration('use_sim_time')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='仿真为 true，真机为 false',
    )

    # =========================================================================
    # Mid-360 多帧累积 -> /sentry/scan
    # 说明：大 yaw 以 3 rad/s 连续旋转，2.5 秒可以扫过一整圈，
    #       把这段窗口内的点云按 TF 累积到 odom，再转到当前 base_link。
    # 命名空间：节点放进 /sentry，/tf -> tf、/tf_static -> tf_static，
    #           让 TransformListener 监听 /sentry/tf、/sentry/tf_static。
    # =========================================================================
    scan_accumulator = Node(
        package='sentry_navigation',
        executable='mid360_scan_accumulator',
        name='mid360_scan_accumulator',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'target_frame': 'base_link',
            'accum_frame': 'odom',
            'window_sec': 2.5,
            'publish_rate': 10.0,
            'min_height': 0.12,
            'max_height': 0.45,
            'range_min': 0.3,
            'range_max': 12.0,
            'self_radius': 0.45,
            'voxel_size': 0.05,
            'angle_bins': 720,
            'point_step': 2,
        }],
    )

    sentry_group = GroupAction([
        PushRosNamespace(namespace='sentry'),
        SetRemap('/tf', 'tf'),
        SetRemap('/tf_static', 'tf_static'),
        scan_accumulator,
    ])

    return LaunchDescription([
        use_sim_time_arg,
        sentry_group,
    ])
