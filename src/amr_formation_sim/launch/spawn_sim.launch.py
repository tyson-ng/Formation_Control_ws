import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('amr_formation_sim')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    world_file = os.path.join(pkg_share, 'worlds', 'empty_arena.sdf')
    model_file = os.path.join(pkg_share, 'models', 'amr_bot.sdf')
    bridge_config = os.path.join(pkg_share, 'config', 'gz_bridge.yaml')

    gui_arg = DeclareLaunchArgument('gui', default_value='true', description='Run Gazebo with GUI')
    gz_args = PythonExpression([
        "'-r " + world_file + "' if '", LaunchConfiguration('gui'), "' == 'true' else '-r -s " + world_file + "'"
    ])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args}.items(),
    )

    robots = [
        {'name': 'robot1', 'x': '0.17',  'y': '0.15',  'z': '0.01'},  # Trước - Trái
        {'name': 'robot2', 'x': '-0.23', 'y': '0.15',  'z': '0.01'},  # Sau - Trái
        {'name': 'robot3', 'x': '-0.23', 'y': '-0.15', 'z': '0.01'},  # Sau - Phải
        {'name': 'robot4', 'x': '0.17',  'y': '-0.15', 'z': '0.01'},  # Trước - Phải
    ]

    delayed_spawns = []
    for idx, r in enumerate(robots):
        node = Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-world', 'formation_world',
                '-name', r['name'],
                '-file', model_file,
                '-x', r['x'], '-y', r['y'], '-z', r['z'],
            ],
            output='screen',
        )
        delayed_spawns.append(TimerAction(period=3.0 + idx * 0.2, actions=[node]))

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_config}],
        output='screen',
    )

    return LaunchDescription([gui_arg, gazebo, bridge] + delayed_spawns)
