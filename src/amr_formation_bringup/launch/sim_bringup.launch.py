import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_sim = get_package_share_directory('amr_formation_sim')
    pkg_bringup = get_package_share_directory('amr_formation_bringup')

    rviz_config = os.path.join(pkg_bringup, 'rviz', 'formation_view.rviz')

    # --- Các đối số khởi chạy tổng hợp cho bản V0.3 ---
    gui_arg = DeclareLaunchArgument('gui', default_value='true', description='Show Gazebo 3D window')
    rviz_arg = DeclareLaunchArgument('rviz', default_value='true', description='Launch RViz2')
    sim2real_arg = DeclareLaunchArgument(
        'enable_sim2real', default_value='true',
        description='Enable V0.3 Sim-to-Real wrapper nodes (actuator, odom/IMU, LiDAR)'
    )
    profile_arg = DeclareLaunchArgument(
        'sim_profile', default_value='nominal',
        description='Benchmark profile: ideal | nominal | stress'
    )
    payload_arg = DeclareLaunchArgument(
        'with_payload', default_value='false',
        description='Attach 1.20 kg payload_box onto 4 turntables'
    )
    controller_arg = DeclareLaunchArgument(
        'run_controller', default_value='true',
        description='Launch formation_node automatically (set false for open-loop calibration)'
    )
    loc_mode_arg = DeclareLaunchArgument(
        'localization_mode', default_value='noisy_gt',
        description='odom_realism_node mode: noisy_gt | dead_reckoning'
    )
    kp_arg = DeclareLaunchArgument(
        'kp_gain', default_value='8.0',
        description='Formation shape-keeping gain kp (1/s)'
    )

    enable_sim2real = LaunchConfiguration('enable_sim2real')
    sim_profile = LaunchConfiguration('sim_profile')

    # Tự động định tuyến topic cho formation_node theo cờ enable_sim2real
    odom_suffix = PythonExpression([
        "'odom_noisy' if '", enable_sim2real, "' == 'true' else 'odom'"
    ])
    cmd_suffix = PythonExpression([
        "'cmd_vel_raw' if '", enable_sim2real, "' == 'true' else 'cmd_vel'"
    ])

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_sim, 'launch', 'spawn_sim.launch.py')),
        launch_arguments={
            'gui': LaunchConfiguration('gui'),
            'sim_profile': sim_profile,
            'with_payload': LaunchConfiguration('with_payload'),
        }.items(),
    )

    observer_node = Node(
        package='amr_formation_control',
        executable='formation_observer',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    actuator_node = Node(
        package='amr_formation_control',
        executable='actuator_sim_node',
        parameters=[{
            'use_sim_time': True,
            'profile': sim_profile,
        }],
        condition=IfCondition(enable_sim2real),
        output='screen',
    )

    odom_realism_node = Node(
        package='amr_formation_control',
        executable='odom_realism_node',
        parameters=[{
            'use_sim_time': True,
            'profile': sim_profile,
            'localization_mode': LaunchConfiguration('localization_mode'),
        }],
        condition=IfCondition(enable_sim2real),
        output='screen',
    )

    lidar_filter_node = Node(
        package='amr_formation_control',
        executable='lidar_realism_filter',
        parameters=[{
            'use_sim_time': True,
            'profile': sim_profile,
            # Nhiễu nền Gaussian đã bật sẵn trong gpu_lidar của amr_bot.sdf
            'add_base_noise': False,
        }],
        condition=IfCondition(enable_sim2real),
        output='screen',
    )

    formation_node = Node(
        package='amr_formation_control',
        executable='formation_node',
        parameters=[{
            'use_sim_time': True,
            'odom_topic_suffix': odom_suffix,
            'cmd_vel_topic_suffix': cmd_suffix,
            'kp_gain': LaunchConfiguration('kp_gain'),
        }],
        condition=IfCondition(LaunchConfiguration('run_controller')),
        output='screen',
    )

    # Đợi 5.2 s để 4 robot và payload_box (4.6 s) hoàn tất spawn trước khi cấp lệnh
    delayed_controller = TimerAction(period=5.2, actions=[formation_node])

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )

    return LaunchDescription([
        gui_arg,
        rviz_arg,
        sim2real_arg,
        profile_arg,
        payload_arg,
        controller_arg,
        loc_mode_arg,
        kp_arg,
        sim_launch,
        observer_node,
        actuator_node,
        odom_realism_node,
        lidar_filter_node,
        delayed_controller,
        rviz_node,
    ])
