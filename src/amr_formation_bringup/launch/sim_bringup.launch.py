import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_sim = get_package_share_directory('amr_formation_sim')
    pkg_bringup = get_package_share_directory('amr_formation_bringup')

    rviz_config = os.path.join(pkg_bringup, 'rviz', 'formation_view.rviz')

    gui_arg = DeclareLaunchArgument('gui', default_value='true', description='Show Gazebo 3D window')
    rviz_arg = DeclareLaunchArgument('rviz', default_value='true', description='Launch RViz2')

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_sim, 'launch', 'spawn_sim.launch.py')),
        launch_arguments={'gui': LaunchConfiguration('gui')}.items(),
    )

    observer_node = Node(
        package='amr_formation_control',
        executable='formation_observer',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )

    return LaunchDescription([gui_arg, rviz_arg, sim_launch, observer_node, rviz_node])
