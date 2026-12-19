#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
文件来源：本项目编写，参照 ZCR_27_sentry 的 nav.launch.py，
          按北极熊方案统一放进 /sentry 命名空间。
文件作用：
  仿真/真机共用的导航启动：
    1) Nav2：map_server + AMCL + planner + controller + BT（namespace=sentry）
    2) nav2_start：等 /sentry/scan 和 map->base_link 就绪后手动激活 lifecycle
    3) mid360_scan_accumulator：Mid-360 点云多帧累积成 /sentry/scan
    4) 可选：哨兵巡逻决策树

调用方：
  仿真：sentry_sim/launch/sim.launch.py 在机器人生成后 include 本文件

用法：
  ros2 launch sentry_navigation nav.launch.py use_sim_time:=true patrol:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap


def generate_launch_description():
    # 本包和 nav2_bringup 的安装目录（用来拼地图、参数、官方 launch 的路径）
    pkg_share = get_package_share_directory('sentry_navigation')
    nav2_bringup_share = get_package_share_directory('nav2_bringup')

    # 默认地图 yaml 和 Nav2 参数文件的绝对路径
    default_map = os.path.join(pkg_share, 'maps', 'rmul_2027.yaml')
    default_params = os.path.join(pkg_share, 'config', 'nav2_params.yaml')

    # 从 launch 命令行读取两个参数（运行时才求值）
    use_sim_time = LaunchConfiguration('use_sim_time')
    patrol = LaunchConfiguration('patrol')

    # =========================================================================
    # 1. launch 参数
    # =========================================================================
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='仿真为 true，真机为 false',
    )
    patrol_arg = DeclareLaunchArgument(
        'patrol', default_value='false',
        description='是否启动哨兵巡逻决策树',
    )
    map_arg = DeclareLaunchArgument('map', default_value=default_map)
    # 注意：参数名不能叫 params_file。
    # 父 launch 上下文里可能已经有空的 params_file，同名参数的默认值不会覆盖它，
    # Nav2 会拿到空路径并报 FileNotFoundError。这里叫 nav2_params_file。
    params_arg = DeclareLaunchArgument(
        'nav2_params_file', default_value=default_params,
    )

    # =========================================================================
    # 2. Nav2：整体放进 /sentry
    # 说明：
    #   use_namespace='true' + namespace='sentry' 会让 bringup_launch.py 内部
    #   PushRosNamespace('sentry')，并用 RewrittenYaml(root_key='sentry')
    #   自动把 nav2_params.yaml 包成 sentry:，所以 yaml 结构不用改。
    #   不要把这个 include 放进下面的 sentry_group，否则会变成 /sentry/sentry。
    #   Nav2 自己会做 /tf -> tf、/tf_static -> tf_static 重映射，
    #   所以它的 TF 也在 /sentry/tf、/sentry/tf_static。
    # =========================================================================
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_share, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            # 地图 yaml 路径：传给 map_server 的 yaml_filename
            'map': LaunchConfiguration('map'),
            # 仿真为 true，真机为 false
            'use_sim_time': use_sim_time,
            # Nav2 参数文件；注意 launch 参数名叫 params_file，我们外部叫 nav2_params_file
            'params_file': LaunchConfiguration('nav2_params_file'),
            # 关闭自动启动，由 nav2_start 手动按顺序激活（等 scan 和 TF 就绪）
            'autostart': 'false',
            # 不用 slam，用 map_server 加载现成地图
            'slam': 'False',
            # 不用组件容器（每个 Nav2 节点独立进程，方便排错）
            'use_composition': 'False',
            # 节点崩了不自动重启
            'use_respawn': 'False',
            # 命名空间：整套 Nav2 放进 /sentry
            'namespace': 'sentry',
            # 是否真正应用上面这个命名空间（true 才会 PushRosNamespace）
            'use_namespace': 'true',
        }.items(),
    )

    # =========================================================================
    # 3. Nav2 生命周期启动（服务名在 /sentry 下）
    #    作用：先激活 localization，再等 /sentry/scan 和 TF，最后激活 navigation
    # =========================================================================
    nav2_start = Node(
        package='sentry_navigation',
        executable='nav2_start',
        name='nav2_start',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # =========================================================================
    # 4. Mid-360 多帧累积 -> /sentry/scan
    # 说明：大 yaw 以 3 rad/s 连续旋转，2.5 秒可以扫过一整圈，
    #       把这段窗口内的点云按 TF 累积到 odom，再转到当前 base_link。
    # =========================================================================
    scan_accumulator = Node(
        package='sentry_navigation',
        executable='mid360_scan_accumulator',
        name='mid360_scan_accumulator',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'target_frame': 'base_link',   # 输出的 /sentry/scan 在 base_link 系下
            'accum_frame': 'odom',         # 攒点用的固定世界系（不随车动）
            'window_sec': 2.5,             # 累积最近 2.5 秒的点云（3 rad/s × 2.5 s > 2π）
            'publish_rate': 10.0,          # /sentry/scan 发布频率（Hz）
            'min_height': 0.12,            # 只保留高度 0.12 m 以上的点（去掉地面）
            'max_height': 0.45,            # 只保留高度 0.45 m 以下的点（去掉高台面）
            'range_min': 0.3,              # 最近有效距离（米）
            'range_max': 12.0,             # 最远有效距离（米）
            'self_radius': 0.45,           # 自车半径：去掉 0.45 m 内的云台结构点
            'voxel_size': 0.05,            # 体素降采样格子大小（5 cm）
            'angle_bins': 720,             # 一圈切成 720 个角度箱
            'point_step': 2,               # 每 2 个点取 1 个，降低 CPU
        }],
    )

    # =========================================================================
    # 5. 巡逻决策树（可选）
    # 说明：sentry_patrol.py 内部用 BasicNavigator(namespace='sentry')，
    #       节点名和 action 都在 /sentry 下。
    # =========================================================================
    sentry_patrol = Node(
        package='sentry_navigation',
        executable='sentry_patrol',
        name='sentry_patrol',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        # 只有 patrol:=true 时才启动
        condition=IfCondition(patrol),
    )

    # =========================================================================
    # 6. 非 Nav2 节点统一放进 /sentry
    # 说明：/tf -> tf、/tf_static -> tf_static 让 TransformListener 监听
    #       /sentry/tf；nav2_start 的 TF 检查和 scan_accumulator 的累积都靠它。
    # =========================================================================
    sentry_group = GroupAction([
        PushRosNamespace(namespace='sentry'),   # 节点名都变成 /sentry/xxx
        SetRemap('/tf', 'tf'),                  # /tf -> /sentry/tf
        SetRemap('/tf_static', 'tf_static'),    # /tf_static -> /sentry/tf_static
        nav2_start,
        scan_accumulator,
        sentry_patrol,
    ])

    return LaunchDescription([
        use_sim_time_arg,
        patrol_arg,
        map_arg,
        params_arg,
        nav2,
        sentry_group,
    ])
