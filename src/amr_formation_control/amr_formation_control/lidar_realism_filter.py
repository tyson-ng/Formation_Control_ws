#!/usr/bin/env python3
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


LIDAR_PROFILES = {
    'ideal':   {'base_sigma_r': 0.000, 'extra_noise_coeff': 0.000, 'dropout_prob': 0.00, 'enable_motion_skew': False},
    'nominal': {'base_sigma_r': 0.012, 'extra_noise_coeff': 0.002, 'dropout_prob': 0.02, 'enable_motion_skew': True},
    'stress':  {'base_sigma_r': 0.030, 'extra_noise_coeff': 0.004, 'dropout_prob': 0.04, 'enable_motion_skew': True},
}


def yaw_from_quaternion(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class LidarRealismFilterNode(Node):
    def __init__(self):
        super().__init__('lidar_realism_filter')

        # --- Tham số cấu hình mô phỏng nhiễu và biến dạng LiDAR 2D ---
        self.declare_parameter('profile', 'nominal')                   # ideal | nominal | stress
        self.declare_parameter('add_base_noise', True)                 # Đặt False nếu plugin gpu_lidar trong SDF đã bật noise
        self.declare_parameter('base_sigma_r', 0.012)                  # Độ lệch chuẩn khoảng cách nền (m)
        self.declare_parameter('extra_noise_coeff', 0.002)             # Hệ số nhiễu tăng theo bình phương cự ly (1/m)
        self.declare_parameter('grazing_angle_deg', 70.0)              # Ngưỡng góc tới xiên gây mất tia (độ)
        self.declare_parameter('dropout_prob', 0.02)                   # Xác suất gán inf khi chiếu xiên vượt ngưỡng
        self.declare_parameter('enable_motion_skew', True)             # Bật/tắt méo quét do chuyển động quay
        self.declare_parameter('scan_period', 0.10)                    # Chu kỳ 1 vòng quét LiDAR 10 Hz (s)
        self.declare_parameter('simulate_teammate_occlusion', False)   # Bật nếu SDF chưa dựng trụ che khuất đồng đội
        self.declare_parameter('teammate_radius', 0.055)               # Bán kính thân xe đồng đội gây che khuất (m)

        self.rng = np.random.default_rng()
        self.robot_names = ['robot1', 'robot2', 'robot3', 'robot4']
        self.current_profile = None
        self.apply_profile_if_changed()

        self.poses = {}
        self.omegas = {name: 0.0 for name in self.robot_names}
        self.scan_pubs = {}

        for name in self.robot_names:
            self.create_subscription(
                Odometry,
                f'/{name}/odom',
                lambda msg, r_name=name: self.odom_cb(msg, r_name),
                10
            )
            self.create_subscription(
                LaserScan,
                f'/{name}/scan',
                lambda msg, r_name=name: self.scan_cb(msg, r_name),
                10
            )
            self.scan_pubs[name] = self.create_publisher(LaserScan, f'/{name}/scan_realistic', 10)

        self.get_logger().info(
            f'Khoi dong LiDAR Realism Filter (profile={self.current_profile})'
        )

    def apply_profile_if_changed(self):
        profile = str(self.get_parameter('profile').value).lower()
        if profile != self.current_profile and profile in LIDAR_PROFILES:
            cfg = LIDAR_PROFILES[profile]
            self.set_parameters([
                Parameter('base_sigma_r', Parameter.Type.DOUBLE, float(cfg['base_sigma_r'])),
                Parameter('extra_noise_coeff', Parameter.Type.DOUBLE, float(cfg['extra_noise_coeff'])),
                Parameter('dropout_prob', Parameter.Type.DOUBLE, float(cfg['dropout_prob'])),
                Parameter('enable_motion_skew', Parameter.Type.BOOL, bool(cfg['enable_motion_skew'])),
            ])
            self.current_profile = profile
            self.get_logger().info(
                f"LiDAR ap dung profile '{profile}': base_sigma={cfg['base_sigma_r']}m, "
                f"extra_coeff={cfg['extra_noise_coeff']}, skew={cfg['enable_motion_skew']}"
            )

    def odom_cb(self, msg: Odometry, name: str):
        """Lưu vị trí và vận tốc góc quay thực của từng robot để tính méo quét và che khuất."""
        pos = msg.pose.pose.position
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.poses[name] = (float(pos.x), float(pos.y), yaw)
        self.omegas[name] = float(msg.twist.twist.angular.z)

    def scan_cb(self, msg: LaserScan, name: str):
        """Áp dụng che khuất đồng đội, méo quét quay, mất tia góc xiên và nhiễu cự ly cho LaserScan."""
        self.apply_profile_if_changed()

        if self.current_profile == 'ideal':
            self.scan_pubs[name].publish(msg)
            return

        ranges = np.array(msg.ranges, dtype=np.float64)
        n = len(ranges)
        if n == 0 or abs(msg.angle_increment) < 1e-9:
            self.scan_pubs[name].publish(msg)
            return

        angles = msg.angle_min + np.arange(n, dtype=np.float64) * msg.angle_increment

        # 1. Tự che khuất bởi 3 robot đồng đội (tùy chọn phần mềm khi SDF chưa có trụ che tia)
        if bool(self.get_parameter('simulate_teammate_occlusion').value) and name in self.poses:
            x_self, y_self, yaw_self = self.poses[name]
            r_mate = float(self.get_parameter('teammate_radius').value)
            for other_name, (ox, oy, _) in self.poses.items():
                if other_name == name:
                    continue
                dx = ox - x_self
                dy = oy - y_self
                d_center = math.hypot(dx, dy)
                if d_center <= r_mate:
                    continue
                bearing_local = wrap_angle(math.atan2(dy, dx) - yaw_self)
                half_ang = math.asin(min(1.0, r_mate / d_center))
                ang_diff = np.abs(np.arctan2(np.sin(angles - bearing_local), np.cos(angles - bearing_local)))
                hit_mask = ang_diff <= half_ang
                hit_dist = d_center - r_mate
                if hit_dist < msg.range_min:
                    ranges[hit_mask] = np.inf
                else:
                    ranges[hit_mask] = np.minimum(ranges[hit_mask], hit_dist)

        # 2. Méo quét do chuyển động quay trong chu kỳ T_scan (Motion Skew)
        if bool(self.get_parameter('enable_motion_skew').value):
            omega_i = self.omegas.get(name, 0.0)
            if abs(omega_i) > 1e-4:
                t_scan = float(self.get_parameter('scan_period').value)
                t_rel = (np.arange(n, dtype=np.float64) / float(n)) - 0.5
                delta_psi = omega_i * t_rel * t_scan
                src_idx = np.round((angles - delta_psi - msg.angle_min) / msg.angle_increment).astype(int) % n
                ranges = ranges[src_idx]

        valid = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max)

        # 3. Mất tia (gán inf) khi góc tới xiên vượt ngưỡng (ước lượng từ các tia lân cận)
        dropout_prob = max(0.0, float(self.get_parameter('dropout_prob').value))
        if dropout_prob > 0.0 and np.any(valid):
            r_prev = np.roll(ranges, 1)
            r_next = np.roll(ranges, -1)
            neigh_valid = valid & np.isfinite(r_prev) & np.isfinite(r_next)
            dr = 0.5 * (r_next - r_prev)
            ds_arc = np.maximum(ranges * abs(msg.angle_increment), 1e-6)
            tan_thresh = math.tan(math.radians(float(self.get_parameter('grazing_angle_deg').value)))
            grazing = neigh_valid & (np.abs(dr) / ds_arc > tan_thresh)
            drop_mask = grazing & (self.rng.random(n) < dropout_prob)
            ranges[drop_mask] = np.inf
            valid = valid & (~drop_mask)

        # 4. Cộng nhiễu Gaussian phụ thuộc bình phương cự ly (và nhiễu nền nếu SDF chưa có)
        base_sigma = float(self.get_parameter('base_sigma_r').value) if bool(self.get_parameter('add_base_noise').value) else 0.0
        extra_coeff = max(0.0, float(self.get_parameter('extra_noise_coeff').value))
        if np.any(valid) and (base_sigma > 0.0 or extra_coeff > 0.0):
            sigma_total = np.sqrt(base_sigma ** 2 + (extra_coeff * (ranges[valid] ** 2)) ** 2)
            noisy_r = ranges[valid] + self.rng.normal(0.0, sigma_total)
            noisy_r = np.where((noisy_r < msg.range_min) | (noisy_r > msg.range_max), np.inf, noisy_r)
            ranges[valid] = noisy_r

        out = LaserScan()
        out.header = msg.header
        out.angle_min = msg.angle_min
        out.angle_max = msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = msg.range_min
        out.range_max = msg.range_max
        out.ranges = ranges.astype(np.float32).tolist()
        out.intensities = msg.intensities
        self.scan_pubs[name].publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = LidarRealismFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
