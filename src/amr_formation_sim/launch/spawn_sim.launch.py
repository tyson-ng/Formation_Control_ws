import os
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


SDF_PROFILES = {
    'ideal': {
        'mu_lat': 1.00, 'mu_lon': 1.00, 'slip_lat': 0.000, 'slip_lon': 0.000,
        'caster_mu': 0.00,
        'imu_g_std': 0.000, 'imu_g_bmean': 0.0000, 'imu_g_bstd': 0.0000, 'imu_g_dyn': 0.0000,
        'imu_a_std': 0.000, 'imu_a_std_z': 0.000, 'imu_a_bmean': 0.000, 'imu_a_bstd': 0.000, 'imu_a_dyn': 0.000,
        'lidar_std': 0.000,
    },
    'nominal': {
        'mu_lat': 0.60, 'mu_lon': 0.90, 'slip_lat': 0.020, 'slip_lon': 0.005,
        'caster_mu': 0.05,
        'imu_g_std': 0.008, 'imu_g_bmean': 0.0005, 'imu_g_bstd': 0.0002, 'imu_g_dyn': 0.0002,
        'imu_a_std': 0.025, 'imu_a_std_z': 0.030, 'imu_a_bmean': 0.010, 'imu_a_bstd': 0.005, 'imu_a_dyn': 0.002,
        'lidar_std': 0.012,
    },
    'stress': {
        'mu_lat': 0.35, 'mu_lon': 0.70, 'slip_lat': 0.040, 'slip_lon': 0.010,
        'caster_mu': 0.05,
        'imu_g_std': 0.020, 'imu_g_bmean': 0.0010, 'imu_g_bstd': 0.0004, 'imu_g_dyn': 0.0006,
        'imu_a_std': 0.050, 'imu_a_std_z': 0.060, 'imu_a_bmean': 0.020, 'imu_a_bstd': 0.010, 'imu_a_dyn': 0.004,
        'lidar_std': 0.030,
    },
}


def build_profiled_sdf(src_path: str, profile: str) -> str:
    """Điều chỉnh ma sát lốp, nhiễu IMU và nhiễu LiDAR trong SDF theo profile được chọn."""
    cfg = SDF_PROFILES.get(profile, SDF_PROFILES['nominal'])
    tree = ET.parse(src_path)
    root = tree.getroot()

    # Ma sát bất đẳng hướng cho 2 bánh chủ động (mu/slip1: ngang theo fdir1=0 0 1, mu2/slip2: dọc)
    for wheel in ('left_wheel', 'right_wheel'):
        for ode in root.findall(f".//link[@name='{wheel}']//friction/ode"):
            for tag, key in (('mu', 'mu_lat'), ('mu2', 'mu_lon'), ('slip1', 'slip_lat'), ('slip2', 'slip_lon')):
                el = ode.find(tag)
                if el is not None:
                    el.text = f"{cfg[key]:.4f}"

    # Ma sát 2 bánh mắt trâu đỡ phụ
    for caster in ('front_caster', 'rear_caster'):
        for ode in root.findall(f".//link[@name='{caster}']//friction/ode"):
            for tag in ('mu', 'mu2'):
                el = ode.find(tag)
                if el is not None:
                    el.text = f"{cfg['caster_mu']:.4f}"

    # Nhiễu con quay hồi chuyển IMU
    for noise in root.findall(".//sensor[@name='imu_sensor']/imu/angular_velocity/*/noise"):
        for tag, key in (
            ('stddev', 'imu_g_std'),
            ('bias_mean', 'imu_g_bmean'),
            ('bias_stddev', 'imu_g_bstd'),
            ('dynamic_bias_stddev', 'imu_g_dyn'),
        ):
            el = noise.find(tag)
            if el is not None:
                el.text = f"{cfg[key]:.6f}"

    # Nhiễu gia tốc kế IMU
    for axis in ('x', 'y', 'z'):
        std_key = 'imu_a_std_z' if axis == 'z' else 'imu_a_std'
        for noise in root.findall(f".//sensor[@name='imu_sensor']/imu/linear_acceleration/{axis}/noise"):
            for tag, key in (
                ('stddev', std_key),
                ('bias_mean', 'imu_a_bmean'),
                ('bias_stddev', 'imu_a_bstd'),
                ('dynamic_bias_stddev', 'imu_a_dyn'),
            ):
                el = noise.find(tag)
                if el is not None:
                    el.text = f"{cfg[key]:.6f}"

    # Nhiễu khoảng cách nền LiDAR
    lidar_std = root.find(".//sensor[@name='lidar']/ray/noise/stddev")
    if lidar_std is not None:
        lidar_std.text = f"{cfg['lidar_std']:.4f}"

    out_path = f'/tmp/amr_bot_{profile}.sdf'
    tree.write(out_path, encoding='utf-8', xml_declaration=True)
    return out_path


def spawn_entities(context, *args, **kwargs):
    pkg_share = get_package_share_directory('amr_formation_sim')
    base_model = os.path.join(pkg_share, 'models', 'amr_bot.sdf')
    payload_model = os.path.join(pkg_share, 'models', 'payload_box.sdf')

    profile = LaunchConfiguration('sim_profile').perform(context).lower()
    with_payload = LaunchConfiguration('with_payload').perform(context).lower() == 'true'
    profiled_model = build_profiled_sdf(base_model, profile)

    robots = [
        {'name': 'robot1', 'x': '0.17',  'y': '0.15',  'z': '0.001'},  # Trước - Trái (mâm xoay: +0.20, +0.15)
        {'name': 'robot2', 'x': '-0.23', 'y': '0.15',  'z': '0.001'},  # Sau - Trái   (mâm xoay: -0.20, +0.15)
        {'name': 'robot3', 'x': '-0.23', 'y': '-0.15', 'z': '0.001'},  # Sau - Phải   (mâm xoay: -0.20, -0.15)
        {'name': 'robot4', 'x': '0.17',  'y': '-0.15', 'z': '0.001'},  # Trước - Phải (mâm xoay: +0.20, -0.15)
    ]

    actions = []
    for idx, r in enumerate(robots):
        node = Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-world', 'formation_world',
                '-name', r['name'],
                '-file', profiled_model,
                '-x', r['x'], '-y', r['y'], '-z', r['z'],
            ],
            output='screen',
        )
        actions.append(TimerAction(period=3.0 + idx * 0.2, actions=[node]))

    if with_payload:
        payload_node = Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-world', 'formation_world',
                '-name', 'payload_box',
                '-file', payload_model,
                '-x', '0.0', '-y', '0.0', '-z', '0.116',
            ],
            output='screen',
        )
        actions.append(TimerAction(period=4.6, actions=[payload_node]))

    return actions


def generate_launch_description():
    pkg_share = get_package_share_directory('amr_formation_sim')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    world_file = os.path.join(pkg_share, 'worlds', 'empty_arena.sdf')
    bridge_config = os.path.join(pkg_share, 'config', 'gz_bridge.yaml')

    gui_arg = DeclareLaunchArgument('gui', default_value='true', description='Run Gazebo with GUI')
    profile_arg = DeclareLaunchArgument(
        'sim_profile', default_value='nominal', description='Physics/sensor profile: ideal | nominal | stress'
    )
    payload_arg = DeclareLaunchArgument(
        'with_payload', default_value='false', description='Spawn 1.20 kg payload_box on 4 turntables'
    )

    gz_args = PythonExpression([
        "'-r " + world_file + "' if '", LaunchConfiguration('gui'), "' == 'true' else '-r -s " + world_file + "'"
    ])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args}.items(),
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_config}],
        output='screen',
    )

    return LaunchDescription([
        gui_arg,
        profile_arg,
        payload_arg,
        gazebo,
        bridge,
        OpaqueFunction(function=spawn_entities),
    ])
