#!/usr/bin/env python3
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from nav_msgs.msg import Odometry


ODOM_PROFILES = {
    'ideal':   {'sigma_g': 0.000, 'sigma_bw': 0.0000, 'bias_mean': 0.0000, 'bias_stddev': 0.0000, 'scale_err': 0.000, 'enable_quant': False},
    'nominal': {'sigma_g': 0.008, 'sigma_bw': 0.0002, 'bias_mean': 0.0005, 'bias_stddev': 0.0002, 'scale_err': 0.005, 'enable_quant': True},
    'stress':  {'sigma_g': 0.020, 'sigma_bw': 0.0006, 'bias_mean': 0.0010, 'bias_stddev': 0.0004, 'scale_err': 0.010, 'enable_quant': True},
}


def yaw_from_quaternion(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class OdomRealismNode(Node):
    def __init__(self):
        super().__init__('odom_realism_node')

        # --- Cấu hình bộ tham số cảm biến & chế độ ước lượng vị trí ---
        self.declare_parameter('profile', 'nominal')               # ideal | nominal | stress
        self.declare_parameter('localization_mode', 'dead_reckoning')  # dead_reckoning | noisy_gt
        self.declare_parameter('wheel_radius', 0.02305)            # Bán kính bánh xe (m)
        self.declare_parameter('wheel_separation', 0.0925)         # Khoảng cách hai bánh xe (m)
        self.declare_parameter('encoder_ppr', 1440)                # Độ phân giải encoder (xung/vòng)
        self.declare_parameter('enable_quant', True)               # Bật/tắt lượng tử hóa góc bánh xe
        self.declare_parameter('sigma_g', 0.008)                   # Nhiễu trắng vận tốc góc IMU (rad/s)
        self.declare_parameter('sigma_bw', 0.0002)                 # Độ lệch chuẩn trôi điểm không Gauss-Markov (rad/s)
        self.declare_parameter('bias_mean', 0.0005)                # Độ lệch điểm không khởi tạo trung bình (rad/s)
        self.declare_parameter('bias_stddev', 0.0002)              # Độ lệch chuẩn điểm không khởi tạo (rad/s)
        self.declare_parameter('tau_b', 300.0)                     # Thời gian tương quan độ trôi bias IMU (s)
        self.declare_parameter('scale_err', 0.005)                 # Sai số hệ số tỷ lệ con quay hồi chuyển
        self.declare_parameter('pos_noise_std', 0.003)             # Nhiễu vị trí khi dùng chế độ noisy_gt (m)
        self.declare_parameter('reset_drift', False)               # Đặt True để đồng bộ lại pose ước lượng về chuẩn

        self.rng = np.random.default_rng()
        self.robot_names = ['robot1', 'robot2', 'robot3', 'robot4']
        self.current_profile = None

        self.prev_gt = {}
        self.est_pose = {}
        self.wheel_phi_true = {}
        self.wheel_phi_quant = {}
        self.gyro_bias = {}

        self.apply_profile_if_changed()

        self.odom_pubs = {}
        for name in self.robot_names:
            self.create_subscription(
                Odometry,
                f'/{name}/odom',
                lambda msg, r_name=name: self.odom_cb(msg, r_name),
                10
            )
            self.odom_pubs[name] = self.create_publisher(Odometry, f'/{name}/odom_noisy', 10)

        self.get_logger().info(
            f'Khoi dong Odom/IMU Realism Node (profile={self.current_profile})'
        )

    def _init_bias(self):
        b_mean = float(self.get_parameter('bias_mean').value)
        b_std = float(self.get_parameter('bias_stddev').value)
        for name in self.robot_names:
            sign = 1.0 if self.rng.random() >= 0.5 else -1.0
            self.gyro_bias[name] = sign * abs(b_mean + self.rng.normal(0.0, b_std))

    def apply_profile_if_changed(self):
        profile = str(self.get_parameter('profile').value).lower()
        if profile != self.current_profile and profile in ODOM_PROFILES:
            cfg = ODOM_PROFILES[profile]
            self.set_parameters([
                Parameter('sigma_g', Parameter.Type.DOUBLE, float(cfg['sigma_g'])),
                Parameter('sigma_bw', Parameter.Type.DOUBLE, float(cfg['sigma_bw'])),
                Parameter('bias_mean', Parameter.Type.DOUBLE, float(cfg['bias_mean'])),
                Parameter('bias_stddev', Parameter.Type.DOUBLE, float(cfg['bias_stddev'])),
                Parameter('scale_err', Parameter.Type.DOUBLE, float(cfg['scale_err'])),
                Parameter('enable_quant', Parameter.Type.BOOL, bool(cfg['enable_quant'])),
            ])
            self.current_profile = profile
            self._init_bias()
            self.get_logger().info(
                f"Odom/IMU ap dung profile '{profile}': sigma_g={cfg['sigma_g']}, sigma_bw={cfg['sigma_bw']}"
            )

    def odom_cb(self, msg: Odometry, name: str):
        """Nhận odometry chuẩn từ Gazebo, cộng nhiễu encoder + trôi IMU và xuất /odom_noisy."""
        self.apply_profile_if_changed()

        if bool(self.get_parameter('reset_drift').value):
            self.prev_gt.clear()
            self.est_pose.clear()
            self.wheel_phi_true.clear()
            self.wheel_phi_quant.clear()
            self._init_bias()
            self.set_parameters([Parameter('reset_drift', Parameter.Type.BOOL, False)])

        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        theta = yaw_from_quaternion(msg.pose.pose.orientation)
        t_sec = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9

        if self.current_profile == 'ideal':
            self.odom_pubs[name].publish(msg)
            self.prev_gt[name] = (x, y, theta, t_sec)
            self.est_pose[name] = [x, y, theta]
            return

        if name not in self.prev_gt:
            self.prev_gt[name] = (x, y, theta, t_sec)
            self.est_pose[name] = [x, y, theta]
            self.wheel_phi_true[name] = [0.0, 0.0]
            self.wheel_phi_quant[name] = [0.0, 0.0]
            self.odom_pubs[name].publish(msg)
            return

        px, py, ptheta, pt = self.prev_gt[name]
        dt = t_sec - pt
        self.prev_gt[name] = (x, y, theta, t_sec)
        if dt <= 1e-6 or dt > 0.5:
            return

        # 1. Tính dịch chuyển tịnh tiến và xoay thực tế giữa hai chu kỳ
        dx = x - px
        dy = y - py
        dtheta = wrap_angle(theta - ptheta)
        mid_theta = ptheta + 0.5 * dtheta
        ds = dx * math.cos(mid_theta) + dy * math.sin(mid_theta)
        w_true = dtheta / dt

        # 2. Lượng tử hóa góc quay hai bánh theo độ phân giải Encoder (1440 PPR)
        r_w = max(float(self.get_parameter('wheel_radius').value), 1e-6)
        b = max(float(self.get_parameter('wheel_separation').value), 1e-6)
        ppr = max(1, int(self.get_parameter('encoder_ppr').value))

        if bool(self.get_parameter('enable_quant').value):
            dphi_L = (ds - 0.5 * b * dtheta) / r_w
            dphi_R = (ds + 0.5 * b * dtheta) / r_w
            self.wheel_phi_true[name][0] += dphi_L
            self.wheel_phi_true[name][1] += dphi_R

            tick_rad = (2.0 * math.pi) / float(ppr)
            phi_L_q = round(self.wheel_phi_true[name][0] / tick_rad) * tick_rad
            phi_R_q = round(self.wheel_phi_true[name][1] / tick_rad) * tick_rad

            ds_q = 0.5 * r_w * (
                (phi_L_q - self.wheel_phi_quant[name][0])
                + (phi_R_q - self.wheel_phi_quant[name][1])
            )
            self.wheel_phi_quant[name][0] = phi_L_q
            self.wheel_phi_quant[name][1] = phi_R_q
        else:
            ds_q = ds

        # 3. Mô hình con quay hồi chuyển: sai số tỷ lệ + Gauss-Markov bias + nhiễu trắng ARW
        sigma_g = max(0.0, float(self.get_parameter('sigma_g').value))
        sigma_bw = max(0.0, float(self.get_parameter('sigma_bw').value))
        tau_b = max(1.0, float(self.get_parameter('tau_b').value))
        scale_err = float(self.get_parameter('scale_err').value)

        phi_gm = math.exp(-dt / tau_b)
        b_w = (
            phi_gm * self.gyro_bias[name]
            + sigma_bw * math.sqrt(max(0.0, 1.0 - phi_gm * phi_gm)) * float(self.rng.normal())
        )
        self.gyro_bias[name] = b_w

        w_meas = (1.0 + scale_err) * w_true + b_w + sigma_g * float(self.rng.normal())
        dtheta_meas = w_meas * dt

        # 4. Cập nhật trạng thái ước lượng theo chế độ đã chọn
        loc_mode = str(self.get_parameter('localization_mode').value).lower()
        est_x, est_y, est_theta = self.est_pose[name]

        if loc_mode == 'noisy_gt':
            pos_std = max(0.0, float(self.get_parameter('pos_noise_std').value))
            est_x = x + float(self.rng.normal(0.0, pos_std))
            est_y = y + float(self.rng.normal(0.0, pos_std))
            est_theta = wrap_angle(est_theta + dtheta_meas)
        else:
            theta_mid = est_theta + 0.5 * dtheta_meas
            est_x += ds_q * math.cos(theta_mid)
            est_y += ds_q * math.sin(theta_mid)
            est_theta = wrap_angle(est_theta + dtheta_meas)

        self.est_pose[name] = [est_x, est_y, est_theta]

        # 5. Xuất bản bản tin /odom_noisy
        out = Odometry()
        out.header = msg.header
        out.child_frame_id = msg.child_frame_id
        out.pose.pose.position.x = est_x
        out.pose.pose.position.y = est_y
        out.pose.pose.position.z = msg.pose.pose.position.z
        out.pose.pose.orientation.x = 0.0
        out.pose.pose.orientation.y = 0.0
        out.pose.pose.orientation.z = math.sin(est_theta * 0.5)
        out.pose.pose.orientation.w = math.cos(est_theta * 0.5)
        out.twist.twist.linear.x = float(ds_q / dt)
        out.twist.twist.angular.z = float(w_meas)
        self.odom_pubs[name].publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = OdomRealismNode()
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
