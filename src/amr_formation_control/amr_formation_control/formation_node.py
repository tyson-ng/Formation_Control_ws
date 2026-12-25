#!/usr/bin/env python3
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import Twist, PoseStamped
from visualization_msgs.msg import Marker, MarkerArray


def yaw_from_quaternion(q) -> float:
    """Chuyển Quaternion sang góc hướng yaw (rad)."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_from_yaw(yaw: float):
    """Chuyển góc hướng yaw (rad) sang Quaternion (x, y, z, w)."""
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def wrap_angle(angle: float) -> float:
    """Chuẩn hóa góc về khoảng [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


class FormationNode(Node):
    def __init__(self):
        super().__init__('formation_node')

        # --- Tham số định tuyến topic (hỗ trợ chạy trực tiếp hoặc qua lớp Sim-to-Real) ---
        self.declare_parameter('odom_topic_suffix', 'odom')       # 'odom' (lý tưởng) | 'odom_noisy' (có nhiễu cảm biến)
        self.declare_parameter('cmd_vel_topic_suffix', 'cmd_vel') # 'cmd_vel' (trực tiếp) | 'cmd_vel_raw' (qua actuator_sim_node)

        # --- Tham số hình học khung ảo, cơ khí robot và bộ điều khiển ---
        self.declare_parameter('length', 0.40)              # Chiều dài hình chữ nhật đội hình (m)
        self.declare_parameter('width', 0.30)               # Chiều rộng hình chữ nhật đội hình (m)
        self.declare_parameter('epsilon', 0.03)             # Độ lệch tâm khớp mâm xoay phía trước trục bánh (m)
        self.declare_parameter('wheel_separation', 0.0925)  # Khoảng cách hai bánh xe trái - phải (m)
        self.declare_parameter('v_wheel_max', 0.25)         # Giới hạn vận tốc dài tối đa mỗi bánh xe (m/s)
        self.declare_parameter('kp_gain', 8.0)              # Độ lợi hồi tiếp bám hình dạng (1/s)
        self.declare_parameter('k_c', 1.2)                  # Độ lợi bám vị trí tâm quỹ đạo Bézier (1/s)
        self.declare_parameter('k_theta', 1.5)              # Độ lợi bám góc hướng quỹ đạo Bézier (1/s)
        self.declare_parameter('n_iter', 7)                 # Số bước chia đôi khi kẹp tốc độ bánh xe
        self.declare_parameter('active_robots', 4)          # Số robot tham gia điều khiển đội hình (2, 3 hoặc 4)
        self.declare_parameter('fault_robot', 0)            # 0: vận hành bình thường | 1..4: khóa cứng truyền động robot tương ứng

        # --- Tham số chế độ chạy và dẫn đường từ RViz2 2D Goal Pose ---
        self.declare_parameter('motion_mode', 'static')     # static | line | rotate | circle | goal
        self.declare_parameter('v_ref', 0.08)               # Vận tốc tịnh tiến tham chiếu của tâm khung (m/s)
        self.declare_parameter('w_ref', 0.20)               # Vận tốc góc tham chiếu của tâm khung (rad/s)
        self.declare_parameter('goal_x', 1.00)              # Tọa độ X điểm đích (m)
        self.declare_parameter('goal_y', 0.00)              # Tọa độ Y điểm đích (m)
        self.declare_parameter('goal_yaw', 0.00)            # Góc hướng đích (rad)
        self.declare_parameter('auto_goal_from_rviz', True) # Tự chuyển sang chế độ goal khi nhận /goal_pose
        self.declare_parameter('clear_path', False)         # Cờ xóa lịch sử đường đi tâm khung trên RViz2

        self.eps = float(self.get_parameter('epsilon').value)
        self.b = float(self.get_parameter('wheel_separation').value)
        self.robot_names = ['robot1', 'robot2', 'robot3', 'robot4']

        odom_suffix = str(self.get_parameter('odom_topic_suffix').value).lstrip('/')
        cmd_suffix = str(self.get_parameter('cmd_vel_topic_suffix').value).lstrip('/')

        self.poses = {}
        self.last_odom_stamp = None
        self.cmd_pubs = {}

        for name in self.robot_names:
            self.create_subscription(
                Odometry,
                f'/{name}/{odom_suffix}',
                lambda msg, r_name=name: self.odom_callback(msg, r_name),
                10
            )
            self.cmd_pubs[name] = self.create_publisher(Twist, f'/{name}/{cmd_suffix}', 10)

        # Nhận mục tiêu tương tác từ công cụ "2D Goal Pose" trên RViz2
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_pose_callback, 10)

        # Publisher hiển thị tâm khung, quỹ đạo tâm và mũi tên đích trên RViz2
        self.center_path_pub = self.create_publisher(Path, '/formation/center_path', 10)
        self.center_pose_pub = self.create_publisher(PoseStamped, '/formation/center_pose', 10)
        self.goal_marker_pub = self.create_publisher(MarkerArray, '/formation/vs_markers', 10)

        # Trạng thái nội suy đường cong Cubic Bézier cho chế độ goal
        self.bezier_active = False
        self.bezier_pts = None       # Bộ 4 điểm điều khiển (P0, P1, P2, P3)
        self.theta_c0 = 0.0          # Góc hướng khung lúc bắt đầu hành trình (rad)
        self.theta_g = 0.0           # Góc hướng đích (rad)
        self.delta_theta = 0.0       # Độ lệch góc ngắn nhất từ theta_c0 tới theta_g (rad)
        self.tau = 0.0               # Thời gian tiến độ hiện tại trên quỹ đạo (s)
        self.T = 1.0                 # Tổng thời gian dự kiến của hành trình (s)

        self.center_path_msg = Path()
        self.center_path_msg.header.frame_id = 'world'
        self.last_recorded_center = None
        self.max_path_points = 2000

        # Vòng lặp điều khiển chính ở tần số 20 Hz
        self.dt = 0.05
        self.timer = self.create_timer(self.dt, self.control_loop)
        self.get_logger().info(
            f'Khoi dong Virtual Structure Core (odom=/{odom_suffix}, cmd=/{cmd_suffix})'
        )

    def odom_callback(self, msg: Odometry, robot_name: str):
        """Lưu trạng thái (x, y, yaw) mới nhất của từng robot từ odometry."""
        x_i = msg.pose.pose.position.x
        y_i = msg.pose.pose.position.y
        theta_i = yaw_from_quaternion(msg.pose.pose.orientation)
        self.poses[robot_name] = (x_i, y_i, theta_i)
        self.last_odom_stamp = msg.header.stamp

    def start_bezier_goal(self, c_0: np.ndarray, theta_c0: float, g: np.ndarray, theta_g: float):
        """Khởi tạo 4 điểm điều khiển Cubic Bézier và thời gian hành trình T."""
        v_ref = max(float(self.get_parameter('v_ref').value), 0.02)
        omega_ref = max(float(self.get_parameter('w_ref').value), 0.05)

        dist = float(np.linalg.norm(g - c_0))
        delta_theta = wrap_angle(theta_g - theta_c0)
        # Khi đích quá gần (chủ yếu xoay tại chỗ), đặt tay đòn bằng 0 để tránh vòng cung thừa
        h = 0.0 if dist < 0.05 else min(0.55, 0.35 * dist)

        P0 = c_0.copy()
        P3 = g.copy()
        P1 = P0 + h * np.array([math.cos(theta_c0), math.sin(theta_c0)], dtype=float)
        P2 = P3 - h * np.array([math.cos(theta_g), math.sin(theta_g)], dtype=float)

        self.bezier_pts = (P0, P1, P2, P3)
        self.theta_c0 = theta_c0
        self.theta_g = theta_g
        self.delta_theta = delta_theta
        self.tau = 0.0

        # Hệ số 1.5 ứng với vận tốc đỉnh của biên dạng smoothstep s'(0.5) = 1.5
        t_trans = (1.5 * dist) / v_ref
        t_rot = (1.5 * abs(delta_theta)) / omega_ref
        self.T = max(t_trans, t_rot, 0.4)
        self.bezier_active = True

    def goal_pose_callback(self, msg: PoseStamped):
        """Cập nhật tham số đích khi người dùng đặt 2D Goal Pose trên RViz2."""
        g_x = float(msg.pose.position.x)
        g_y = float(msg.pose.position.y)
        theta_g = yaw_from_quaternion(msg.pose.orientation)

        params = [
            Parameter('goal_x', Parameter.Type.DOUBLE, g_x),
            Parameter('goal_y', Parameter.Type.DOUBLE, g_y),
            Parameter('goal_yaw', Parameter.Type.DOUBLE, theta_g),
        ]
        if bool(self.get_parameter('auto_goal_from_rviz').value):
            params.append(Parameter('motion_mode', Parameter.Type.STRING, 'goal'))
        self.set_parameters(params)
        self.bezier_active = False
        self.get_logger().info(
            f'Nhan 2D Goal Pose: g=({g_x:.2f}, {g_y:.2f}) m, theta_g={math.degrees(theta_g):.1f} deg'
        )

    def get_p_R(self) -> np.ndarray:
        """Trả về tọa độ 4 đỉnh hình chữ nhật chuẩn trong hệ tọa độ cục bộ của khung ảo."""
        L = float(self.get_parameter('length').value)
        W = float(self.get_parameter('width').value)
        return np.array([
            [+L / 2.0, +W / 2.0],
            [-L / 2.0, +W / 2.0],
            [-L / 2.0, -W / 2.0],
            [+L / 2.0, -W / 2.0],
        ], dtype=float)

    def align_virtual_structure(self, r_p: np.ndarray, p_R: np.ndarray, active_set: list):
        """Tìm tâm c, góc hướng theta_c và ma trận xoay R_c tối ưu bằng 2D Orthogonal Procrustes."""
        r_act = r_p[active_set]
        p_act = p_R[active_set]

        r_bar = np.mean(r_act, axis=0)
        p_bar = np.mean(p_act, axis=0)

        r_tilde = r_act - r_bar
        p_tilde = p_act - p_bar

        S_x = float(np.sum(p_tilde[:, 0] * r_tilde[:, 0] + p_tilde[:, 1] * r_tilde[:, 1]))
        S_y = float(np.sum(p_tilde[:, 0] * r_tilde[:, 1] - p_tilde[:, 1] * r_tilde[:, 0]))
        theta_c = math.atan2(S_y, S_x)

        cos_c = math.cos(theta_c)
        sin_c = math.sin(theta_c)
        R_c = np.array([[cos_c, -sin_c], [sin_c, cos_c]], dtype=float)
        c = r_bar - (R_c @ p_bar)
        return c, theta_c, R_c

    def compute_vs_velocity(self, c: np.ndarray, theta_c: float):
        """Tính vận tốc tịnh tiến v_c (m/s) và vận tốc góc omega_c (rad/s) cho tâm khung ảo."""
        mode = str(self.get_parameter('motion_mode').value)
        v_ref = float(self.get_parameter('v_ref').value)
        omega_ref = float(self.get_parameter('w_ref').value)
        heading = np.array([math.cos(theta_c), math.sin(theta_c)], dtype=float)

        # Các chế độ bám vận tốc đặt trực tiếp
        if mode == 'line':
            self.bezier_active = False
            return v_ref * heading, 0.0
        if mode == 'rotate':
            self.bezier_active = False
            return np.zeros(2, dtype=float), omega_ref
        if mode == 'circle':
            self.bezier_active = False
            return v_ref * heading, omega_ref

        # Chế độ dẫn đường trơn tới đích (g, theta_g) bằng Cubic Bézier
        if mode == 'goal':
            g = np.array([
                float(self.get_parameter('goal_x').value),
                float(self.get_parameter('goal_y').value),
            ], dtype=float)
            theta_g = float(self.get_parameter('goal_yaw').value)
            k_c = float(self.get_parameter('k_c').value)
            k_theta = float(self.get_parameter('k_theta').value)

            # Khởi tạo lại quỹ đạo nếu chưa kích hoạt hoặc người dùng vừa đổi mục tiêu
            if (
                not self.bezier_active
                or self.bezier_pts is None
                or float(np.linalg.norm(g - self.bezier_pts[3])) > 0.01
                or abs(wrap_angle(theta_g - self.theta_g)) > 0.02
            ):
                self.start_bezier_goal(c, theta_c, g, theta_g)

            P0, P1, P2, P3 = self.bezier_pts
            sigma = min(1.0, self.tau / self.T)
            dsigma_dt = (1.0 / self.T) if sigma < 1.0 else 0.0

            # Biên dạng smoothstep s(sigma) = 3*sigma^2 - 2*sigma^3 để khởi hành và dừng êm
            s = sigma * sigma * (3.0 - 2.0 * sigma)
            ds_dt = 6.0 * sigma * (1.0 - sigma) * dsigma_dt

            oms = 1.0 - s
            # Tọa độ điểm mốc B(s) và vector tiếp tuyến dB/ds
            B_s = (oms ** 3) * P0 + 3.0 * (oms ** 2) * s * P1 + 3.0 * oms * (s ** 2) * P2 + (s ** 3) * P3
            dB_ds = 3.0 * (oms ** 2) * (P1 - P0) + 6.0 * oms * s * (P2 - P1) + 3.0 * (s ** 2) * (P3 - P2)

            # Kết hợp thành phần truyền thẳng theo đường cong và hồi tiếp sửa sai vị trí/góc
            v_c = dB_ds * ds_dt + k_c * (B_s - c)
            omega_c = float(
                self.delta_theta * ds_dt
                + k_theta * wrap_angle(self.theta_c0 + self.delta_theta * s - theta_c)
            )

            # Dừng hẳn khi đã hết thời gian hành trình và nằm trong ngưỡng dung sai đích
            if float(np.linalg.norm(g - c)) < 0.012 and abs(wrap_angle(theta_g - theta_c)) < 0.02 and sigma >= 1.0:
                return np.zeros(2, dtype=float), 0.0
            return v_c, omega_c

        # Mặc định (static): giữ nguyên vị trí đội hình
        self.bezier_active = False
        return np.zeros(2, dtype=float), 0.0

    def publish_center_and_goal(self, c: np.ndarray, theta_c: float, stamp):
        """Xuất tư thế tâm khung, quỹ đạo đã đi và marker đích lên RViz2."""
        x_c, y_c = float(c[0]), float(c[1])
        if bool(self.get_parameter('clear_path').value):
            self.center_path_msg.poses.clear()
            self.last_recorded_center = None
            self.set_parameters([Parameter('clear_path', Parameter.Type.BOOL, False)])

        qx, qy, qz, qw = quaternion_from_yaw(theta_c)

        pose_stamped = PoseStamped()
        pose_stamped.header.stamp = stamp
        pose_stamped.header.frame_id = 'world'
        pose_stamped.pose.position.x = x_c
        pose_stamped.pose.position.y = y_c
        pose_stamped.pose.position.z = 0.01
        pose_stamped.pose.orientation.x = qx
        pose_stamped.pose.orientation.y = qy
        pose_stamped.pose.orientation.z = qz
        pose_stamped.pose.orientation.w = qw
        self.center_pose_pub.publish(pose_stamped)

        # Chỉ thêm điểm vào Path khi tâm khung dịch chuyển tối thiểu 5 mm để tiết kiệm bộ nhớ
        if (
            self.last_recorded_center is None
            or math.hypot(x_c - self.last_recorded_center[0], y_c - self.last_recorded_center[1]) >= 0.005
        ):
            self.center_path_msg.poses.append(pose_stamped)
            if len(self.center_path_msg.poses) > self.max_path_points:
                self.center_path_msg.poses.pop(0)
            self.last_recorded_center = (x_c, y_c)

        self.center_path_msg.header.stamp = stamp
        self.center_path_pub.publish(self.center_path_msg)

        # Hiển thị mũi tên đích màu xanh ngọc khi ở chế độ goal, xóa marker ở các chế độ khác
        ma = MarkerArray()
        goal_m = Marker()
        goal_m.header.frame_id = 'world'
        goal_m.header.stamp = stamp
        goal_m.ns = 'vs_goal'
        goal_m.id = 0
        if str(self.get_parameter('motion_mode').value) == 'goal':
            g_x = float(self.get_parameter('goal_x').value)
            g_y = float(self.get_parameter('goal_y').value)
            theta_g = float(self.get_parameter('goal_yaw').value)
            goal_m.type = Marker.ARROW
            goal_m.action = Marker.ADD
            goal_m.pose.position.x = g_x
            goal_m.pose.position.y = g_y
            goal_m.pose.position.z = 0.06
            goal_m.pose.orientation.z = math.sin(theta_g * 0.5)
            goal_m.pose.orientation.w = math.cos(theta_g * 0.5)
            goal_m.scale.x = 0.16
            goal_m.scale.y = 0.025
            goal_m.scale.z = 0.025
            goal_m.color.r, goal_m.color.g, goal_m.color.b, goal_m.color.a = (0.1, 0.95, 0.95, 0.95)
        else:
            goal_m.action = Marker.DELETE
        ma.markers.append(goal_m)
        self.goal_marker_pub.publish(ma)

    def control_loop(self):
        """Vòng lặp điều khiển chính 20 Hz: khớp khung -> dịch khung -> kẹp tốc độ -> xuất cmd_vel."""
        if len(self.poses) < 4 or self.last_odom_stamp is None:
            return

        k_p = float(self.get_parameter('kp_gain').value)
        v_max = max(float(self.get_parameter('v_wheel_max').value), 1e-6)
        N_iter = max(1, int(self.get_parameter('n_iter').value))
        m = max(2, min(4, int(self.get_parameter('active_robots').value)))
        active_set = list(range(m))
        p_R = self.get_p_R()

        # Tính tọa độ thực của 4 khớp mâm xoay lệch tâm phía trước trục bánh
        r_p = np.zeros((4, 2), dtype=float)
        thetas = np.zeros(4, dtype=float)
        for idx, name in enumerate(self.robot_names):
            x_i, y_i, theta_i = self.poses[name]
            thetas[idx] = theta_i
            r_p[idx, 0] = x_i + self.eps * math.cos(theta_i)
            r_p[idx, 1] = y_i + self.eps * math.sin(theta_i)

        # Khớp khung ảo vào các điểm mâm xoay hiện tại và tính tọa độ 4 đỉnh chuẩn trên bản đồ
        c, theta_c, R_c = self.align_virtual_structure(r_p, p_R, active_set)
        p_curr = c + (p_R @ R_c.T)

        # Tính vận tốc tâm khung mong muốn theo chế độ vận hành
        v_c, omega_c = self.compute_vs_velocity(c, theta_c)
        self.publish_center_and_goal(c, theta_c, self.last_odom_stamp)

        def eval_commands(lam: float):
            """Tính lệnh (u, omega) của từng robot và tốc độ bánh lớn nhất ứng với hệ số bước dịch lam."""
            c_next = c + lam * v_c * self.dt
            theta_next = theta_c + lam * omega_c * self.dt
            cos_n, sin_n = math.cos(theta_next), math.sin(theta_next)
            R_next = np.array([[cos_n, -sin_n], [sin_n, cos_n]], dtype=float)
            p_target = c_next + (p_R @ R_next.T)

            u_arr = np.zeros(4, dtype=float)
            omega_arr = np.zeros(4, dtype=float)
            v_peak = 0.0

            for idx in active_set:
                theta_i = thetas[idx]
                # Luật bám 2-DOF: vận tốc truyền thẳng đỉnh khung + hồi tiếp sửa sai vị trí
                v_ff = (p_target[idx] - p_curr[idx]) / self.dt
                e_i = p_curr[idx] - r_p[idx]
                v_p = v_ff + k_p * e_i

                # Nghịch đảo tuyến tính hóa hồi tiếp tại điểm lệch tâm eps để ra (u_i, omega_i)
                u_i = float(v_p[0] * math.cos(theta_i) + v_p[1] * math.sin(theta_i))
                omega_i = float((-v_p[0] * math.sin(theta_i) + v_p[1] * math.cos(theta_i)) / self.eps)

                u_arr[idx] = u_i
                omega_arr[idx] = omega_i

                # Quy đổi sang vận tốc dài hai bánh trái - phải để kiểm tra bão hòa cơ khí
                v_L = u_i - 0.5 * self.b * omega_i
                v_R = u_i + 0.5 * self.b * omega_i
                v_peak = max(v_peak, abs(v_L), abs(v_R))

            return v_peak, u_arr, omega_arr

        # Kẹp vùng với tới: tìm hệ số bước dịch lớn nhất lambda_star trong [0, 1] không vượt v_max
        v_peak_1, u_1, omega_1 = eval_commands(1.0)
        if v_peak_1 <= v_max:
            lambda_star = 1.0
            v_peak, u_sel, omega_sel = v_peak_1, u_1, omega_1
        else:
            v_peak_0, u_0, omega_0 = eval_commands(0.0)
            if v_peak_0 >= v_max:
                # Dừng dịch chuyển khung để ưu tiên kéo các robot về đúng hình dạng
                lambda_star = 0.0
                v_peak, u_sel, omega_sel = v_peak_0, u_0, omega_0
            else:
                lo, hi = 0.0, 1.0
                v_peak, u_sel, omega_sel = v_peak_0, u_0, omega_0
                for _ in range(N_iter):
                    mid = 0.5 * (lo + hi)
                    v_peak_m, u_m, omega_m = eval_commands(mid)
                    if v_peak_m <= v_max:
                        lo = mid
                        v_peak, u_sel, omega_sel = v_peak_m, u_m, omega_m
                    else:
                        hi = mid
                lambda_star = lo

        # Đồng bộ tiến độ thời gian quỹ đạo Bézier theo tỷ lệ bước dịch thực tế lambda_star
        if self.bezier_active:
            self.tau = min(self.T, self.tau + lambda_star * self.dt)

        # Thu nhỏ đồng tỷ lệ toàn bộ lệnh nếu vẫn vượt v_max (giữ nguyên hướng chuyển động mâm xoay)
        scale = v_max / max(v_peak, v_max)
        u_cmd = scale * u_sel
        omega_cmd = scale * omega_sel

        # Xuất lệnh vận tốc tới từng robot (ngắt lệnh nếu robot đang bị khóa cứng sự cố)
        fault_idx = int(self.get_parameter('fault_robot').value) - 1
        for idx, name in enumerate(self.robot_names):
            cmd = Twist()
            if idx in active_set and idx != fault_idx:
                cmd.linear.x = float(u_cmd[idx])
                cmd.angular.z = float(omega_cmd[idx])
            self.cmd_pubs[name].publish(cmd)

    def stop_all_robots(self):
        """Gửi lệnh dừng khẩn cấp (vận tốc 0) tới toàn bộ 4 robot khi tắt node."""
        stop_cmd = Twist()
        for name in self.robot_names:
            if name in self.cmd_pubs:
                self.cmd_pubs[name].publish(stop_cmd)


def main(args=None):
    rclpy.init(args=args)
    node = FormationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_all_robots()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
