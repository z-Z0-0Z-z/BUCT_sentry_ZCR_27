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
    4) 可选：哨兵比赛决策树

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
from launch_ros.actions import Node, PushRosNamespace, SetParameter, SetRemap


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
        description='是否启动哨兵比赛决策树',
    )
    simulate_match_arg = DeclareLaunchArgument(
        'simulate_match', default_value='false',
        description='是否使用仿真比赛状态（真机等待外部比赛状态）',
    )
    match_sim_params_arg = DeclareLaunchArgument(
        'match_sim_params_file', default_value=os.path.join(pkg_share, 'config', 'match_sim_params.yaml'),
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
        parameters=[os.path.join(pkg_share, 'config', 'mid360_scan_params.yaml'),
                    {'use_sim_time': use_sim_time}],
    )

    # =========================================================================
    # 5. 比赛决策树（可选）
    # 说明：比赛状态驱动目标切换，所有目标经统一导航代理执行。
    # =========================================================================
    sentry_patrol = Node(
        package='sentry_navigation',
        executable='sentry_patrol',
        name='sentry_patrol',
        output='screen',
        parameters=[os.path.join(pkg_share, 'config', 'match_decision_params.yaml'),
                    {'use_sim_time': use_sim_time}],
        # 只有 patrol:=true 时才启动
        condition=IfCondition(patrol),
    )
    match_simulator = GroupAction(
        condition=IfCondition(patrol),
        actions=[Node(
            package='sentry_navigation',
            executable='match_simulator',
            name='match_simulator',
            output='screen',
            parameters=[os.path.join(pkg_share, 'config', 'match_decision_params.yaml'),
                        LaunchConfiguration('match_sim_params_file'), {'use_sim_time': use_sim_time}],
            condition=IfCondition(LaunchConfiguration('simulate_match')),
        )],
    )

    # =========================================================================
    # 6.5 统一导航目标代理与最终速度仲裁
    # 说明：对外提供 /sentry/navigate_to_pose（兼容旧的 _vt 接口）。
    #       通道更短时提前对准并闭环穿洞，普通目标由 Nav2 执行。
    #       放进 sentry_group 以获得 /sentry 命名空间
    #       和 /tf -> /sentry/tf 重映射（和其它节点一致）。
    # =========================================================================
    tunnel_nav_proxy = Node(
        package='sentry_navigation',
        executable='tunnel_nav_proxy',
        name='tunnel_nav_proxy',
        output='screen',
        parameters=[os.path.join(pkg_share, 'config', 'tunnel_nav_params.yaml'),
                    {'use_sim_time': use_sim_time}],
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
        match_simulator,
        tunnel_nav_proxy,
    ])

    return LaunchDescription([
        # bond 心跳超时放宽到 30 s（默认 4 s）。
        # 官方 bringup 只给 lifecycle_manager 传 use_sim_time/autostart/node_names，
        # 不传 params_file，所以 nav2_params.yaml 里的 bond_timeout 读不到；
        # 这里用全局 SetParameter 覆盖两个 lifecycle_manager 的该参数。
        # WSL/Fast DDS 偶发丢心跳，4 s 内 bond 来不及 form，会误判
        # "Server xxx was unable to be reached after 4.00s by bond" 导致启动失败。
        SetParameter(name='bond_timeout', value=30.0),
        use_sim_time_arg,
        patrol_arg,
        simulate_match_arg,
        match_sim_params_arg,
        map_arg,
        params_arg,
        GroupAction([
            # Humble 的 action 由三个服务、两个话题组成，逐项隔离公开的代理接口。
            *[SetRemap(
                '/sentry/navigate_to_pose/_action/' + endpoint,
                '/sentry/navigate_to_pose_internal/_action/' + endpoint)
              for endpoint in ('send_goal', 'get_result', 'cancel_goal', 'feedback', 'status')],
            SetRemap('cmd_vel_smoothed', 'cmd_vel_nav_smoothed'),
            SetRemap('behavior_server:cmd_vel', 'cmd_vel_nav'),
            SetParameter(
                name='default_nav_to_pose_bt_xml',
                value=os.path.join(pkg_share, 'behavior_trees', 'navigate_to_pose.xml')),
            nav2,
        ]),
        sentry_group,
    ])
