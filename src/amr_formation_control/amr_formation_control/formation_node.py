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
    """Chuyển đổi Quaternion sang góc hướng Yaw (rad)."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_from_yaw(yaw: float):
    """Chuyển đổi góc hướng Yaw (rad) sang Quaternion (x, y, z, w)."""
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def wrap_angle(angle: float) -> float:
    """Chuẩn hóa góc về khoảng [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


class FormationNode(Node):
    def __init__(self):
        super().__init__('formation_node')

        # --- Tham số hình học & cơ khí (khớp amr_bot.sdf) ---
        self.declare_parameter('length', 0.40)              # Chiều dài hình chữ nhật L (m)
        self.declare_parameter('width', 0.30)               # Chiều rộng hình chữ nhật W (m)
        self.declare_parameter('epsilon', 0.03)             # Điểm lệch tâm mâm xoay phía trước mũi xe (m)
        self.declare_parameter('wheel_separation', 0.0925)  # Khoảng cách hai bánh xe (m)
        self.declare_parameter('v_wheel_max', 0.25)         # Vận tốc dài tối đa mỗi bánh xe (m/s)
        self.declare_parameter('kp_gain', 8.0)              # Độ lợi kéo giữ khung (kp*dt = 0.40 < 0.618)
        self.declare_parameter('active_robots', 4)          # Số xe tham gia VS (2, 3 hoặc 4)

        # --- Tham số kịch bản chuyển động & dẫn đường RViz2 2D Goal Pose ---
        self.declare_parameter('motion_mode', 'static')     # static | line | rotate | circle | goal
        self.declare_parameter('v_ref', 0.08)               # Vận tốc tịnh tiến tâm hàng (m/s)
        self.declare_parameter('w_ref', 0.20)               # Vận tốc xoay tâm hàng (rad/s)
        self.declare_parameter('goal_x', 1.00)              # Tọa độ đích X (m)
        self.declare_parameter('goal_y', 0.00)              # Tọa độ đích Y (m)
        self.declare_parameter('goal_yaw', 0.00)            # Góc hướng đích (rad)
        self.declare_parameter('auto_goal_from_rviz', True) # Tự chuyển sang chế độ goal khi bấm 2D Goal Pose
        self.declare_parameter('clear_path', False)

        self.eps = float(self.get_parameter('epsilon').value)
        self.wheel_sep = float(self.get_parameter('wheel_separation').value)
        self.robot_names = ['robot1', 'robot2', 'robot3', 'robot4']

        self.poses = {}
        self.last_odom_stamp = None
        self.cmd_pubs = {}

        for name in self.robot_names:
            self.create_subscription(
                Odometry,
                f'/{name}/odom',
                lambda msg, r_name=name: self.odom_callback(msg, r_name),
                10
            )
            self.cmd_pubs[name] = self.create_publisher(Twist, f'/{name}/cmd_vel', 10)

        # Nhận mục tiêu trực tiếp từ công cụ "2D Goal Pose" trên RViz2
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_pose_callback, 10)

        # Publisher quỹ đạo tâm và mũi tên đánh dấu đích trên RViz2
        self.center_path_pub = self.create_publisher(Path, '/formation/center_path', 10)
        self.center_pose_pub = self.create_publisher(PoseStamped, '/formation/center_pose', 10)
        self.goal_marker_pub = self.create_publisher(MarkerArray, '/formation/vs_markers', 10)

        # Trạng thái bộ sinh quỹ đạo trơn Cubic Bézier C2 cho chế độ goal
        self.bezier_active = False
        self.bezier_pts = None
        self.bezier_yaw0 = 0.0
        self.bezier_yaw1 = 0.0
        self.bezier_s = 0.0
        self.bezier_duration = 1.0
        self.last_lambda = 1.0

        self.center_path_msg = Path()
        self.center_path_msg.header.frame_id = 'world'
        self.last_recorded_center = None
        self.max_path_points = 2000

        # Vòng lặp điều khiển 20 Hz (dt = 0.05s)
        self.dt = 0.05
        self.timer = self.create_timer(self.dt, self.control_loop)
        self.get_logger().info(
            'Khoi dong Virtual Structure Core (Procrustes + Reachability + Feedback Linearization + 2D Goal Pose)'
        )

    def odom_callback(self, msg: Odometry, robot_name: str):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        theta = yaw_from_quaternion(msg.pose.pose.orientation)
        self.poses[robot_name] = (x, y, theta)
        self.last_odom_stamp = msg.header.stamp

    def start_bezier_goal(self, xc: float, yc: float, theta_c: float, gx: float, gy: float, gyaw: float):
        """Khởi tạo quỹ đạo Cubic Bézier C2 nối trạng thái hiện tại với điểm đích."""
        v_ref = max(float(self.get_parameter('v_ref').value), 0.02)
        w_ref = max(float(self.get_parameter('w_ref').value), 0.05)

        dist = math.hypot(gx - xc, gy - yc)
        dyaw = wrap_angle(gyaw - theta_c)
        handle = 0.0 if dist < 0.05 else min(0.55, 0.35 * dist)

        p0 = np.array([xc, yc], dtype=float)
        p1 = p0 + handle * np.array([math.cos(theta_c), math.sin(theta_c)])
        p3 = np.array([gx, gy], dtype=float)
        p2 = p3 - handle * np.array([math.cos(gyaw), math.sin(gyaw)])

        self.bezier_pts = (p0, p1, p2, p3)
        self.bezier_yaw0 = theta_c
        self.bezier_yaw1 = theta_c + dyaw
        self.bezier_s = 0.0
        t_trans = (1.5 * dist) / v_ref
        t_rot = (1.5 * abs(dyaw)) / w_ref
        self.bezier_duration = max(t_trans, t_rot, 0.4)
        self.bezier_active = True

    def goal_pose_callback(self, msg: PoseStamped):
        gx = float(msg.pose.position.x)
        gy = float(msg.pose.position.y)
        gyaw = yaw_from_quaternion(msg.pose.orientation)

        params = [
            Parameter('goal_x', Parameter.Type.DOUBLE, gx),
            Parameter('goal_y', Parameter.Type.DOUBLE, gy),
            Parameter('goal_yaw', Parameter.Type.DOUBLE, gyaw),
        ]
        if bool(self.get_parameter('auto_goal_from_rviz').value):
            params.append(Parameter('motion_mode', Parameter.Type.STRING, 'goal'))
        self.set_parameters(params)
        self.bezier_active = False
        self.get_logger().info(
            f'Nhan 2D Goal Pose: x={gx:.2f}m, y={gy:.2f}m, yaw={math.degrees(gyaw):.1f} deg'
        )

    def get_p_ref(self) -> np.ndarray:
        """Tọa độ 4 đỉnh chuẩn trong hệ quy chiếu Khung Ảo (F^R)."""
        L = float(self.get_parameter('length').value)
        W = float(self.get_parameter('width').value)
        return np.array([
            [+L / 2.0, +W / 2.0],
            [-L / 2.0, +W / 2.0],
            [-L / 2.0, -W / 2.0],
            [+L / 2.0, -W / 2.0],
        ], dtype=float)

    def align_virtual_structure(self, r_points: np.ndarray, p_ref: np.ndarray, active_idx: list):
        """Bước 1: Khớp khung ảo vào vị trí thực của các mâm xoay bằng 2D Orthogonal Procrustes."""
        r_act = r_points[active_idx]
        p_act = p_ref[active_idx]

        r_mean = np.mean(r_act, axis=0)
        p_mean = np.mean(p_act, axis=0)

        r_centered = r_act - r_mean
        p_centered = p_act - p_mean

        s_x = float(np.sum(p_centered[:, 0] * r_centered[:, 0] + p_centered[:, 1] * r_centered[:, 1]))
        s_y = float(np.sum(p_centered[:, 0] * r_centered[:, 1] - p_centered[:, 1] * r_centered[:, 0]))
        theta_c = math.atan2(s_y, s_x)

        cos_t = math.cos(theta_c)
        sin_t = math.sin(theta_c)
        rot_p_mean = np.array([
            cos_t * p_mean[0] - sin_t * p_mean[1],
            sin_t * p_mean[0] + cos_t * p_mean[1],
        ])
        center = r_mean - rot_p_mean
        return float(center[0]), float(center[1]), theta_c

    def compute_desired_vs_velocity(self, xc: float, yc: float, theta_c: float):
        """Bước 2: Tính vận tốc dịch chuyển khung ảo (vx_c, vy_c, omega_c) theo kịch bản."""
        mode = str(self.get_parameter('motion_mode').value)
        v_ref = float(self.get_parameter('v_ref').value)
        w_ref = float(self.get_parameter('w_ref').value)

        if mode == 'line':
            self.bezier_active = False
            return v_ref * math.cos(theta_c), v_ref * math.sin(theta_c), 0.0
        if mode == 'rotate':
            self.bezier_active = False
            return 0.0, 0.0, w_ref
        if mode == 'circle':
            self.bezier_active = False
            return v_ref * math.cos(theta_c), v_ref * math.sin(theta_c), w_ref
        if mode == 'goal':
            gx = float(self.get_parameter('goal_x').value)
            gy = float(self.get_parameter('goal_y').value)
            gyaw = float(self.get_parameter('goal_yaw').value)

            if (not self.bezier_active or self.bezier_pts is None
                    or math.hypot(gx - self.bezier_pts[3][0], gy - self.bezier_pts[3][1]) > 0.01
                    or abs(wrap_angle(gyaw - self.bezier_yaw1)) > 0.02):
                self.start_bezier_goal(xc, yc, theta_c, gx, gy, gyaw)

            p0, p1, p2, p3 = self.bezier_pts
            u = min(1.0, self.bezier_s / self.bezier_duration)
            du_dt = (1.0 / self.bezier_duration) if u < 1.0 else 0.0

            # Biên dạng smoothstep s(u) = 3u^2 - 2u^3 (vận tốc đầu và cuối bằng 0)
            s = u * u * (3.0 - 2.0 * u)
            ds_dt = 6.0 * u * (1.0 - u) * du_dt

            oms = 1.0 - s
            pos_d = (oms ** 3) * p0 + 3.0 * (oms ** 2) * s * p1 + 3.0 * oms * (s ** 2) * p2 + (s ** 3) * p3
            dpos_ds = 3.0 * (oms ** 2) * (p1 - p0) + 6.0 * oms * s * (p2 - p1) + 3.0 * (s ** 2) * (p3 - p2)

            yaw_d = self.bezier_yaw0 + (self.bezier_yaw1 - self.bezier_yaw0) * s
            dyaw_dt = (self.bezier_yaw1 - self.bezier_yaw0) * ds_dt

            # Đồng bộ nhịp tham số Bézier với hệ số Reachability Clamping chu kỳ trước
            self.bezier_s = min(self.bezier_duration, self.bezier_s + self.last_lambda * self.dt)

            vx_c = float(dpos_ds[0] * ds_dt + 1.2 * (pos_d[0] - xc))
            vy_c = float(dpos_ds[1] * ds_dt + 1.2 * (pos_d[1] - yc))
            omega_c = float(dyaw_dt + 1.5 * wrap_angle(yaw_d - theta_c))

            if math.hypot(gx - xc, gy - yc) < 0.012 and abs(wrap_angle(gyaw - theta_c)) < 0.02 and u >= 1.0:
                return 0.0, 0.0, 0.0
            return vx_c, vy_c, omega_c

        self.bezier_active = False
        return 0.0, 0.0, 0.0

    def publish_center_and_goal(self, xc: float, yc: float, theta_c: float, stamp):
        if bool(self.get_parameter('clear_path').value):
            self.center_path_msg.poses.clear()
            self.last_recorded_center = None
            self.set_parameters([Parameter('clear_path', Parameter.Type.BOOL, False)])

        qx, qy, qz, qw = quaternion_from_yaw(theta_c)

        pose_stamped = PoseStamped()
        pose_stamped.header.stamp = stamp
        pose_stamped.header.frame_id = 'world'
        pose_stamped.pose.position.x = float(xc)
        pose_stamped.pose.position.y = float(yc)
        pose_stamped.pose.position.z = 0.01
        pose_stamped.pose.orientation.x = qx
        pose_stamped.pose.orientation.y = qy
        pose_stamped.pose.orientation.z = qz
        pose_stamped.pose.orientation.w = qw
        self.center_pose_pub.publish(pose_stamped)

        if (
            self.last_recorded_center is None
            or math.hypot(xc - self.last_recorded_center[0], yc - self.last_recorded_center[1]) >= 0.005
        ):
            self.center_path_msg.poses.append(pose_stamped)
            if len(self.center_path_msg.poses) > self.max_path_points:
                self.center_path_msg.poses.pop(0)
            self.last_recorded_center = (xc, yc)

        self.center_path_msg.header.stamp = stamp
        self.center_path_pub.publish(self.center_path_msg)

        # Hiển thị mũi tên đích màu xanh ngọc khi chạy chế độ goal
        ma = MarkerArray()
        goal_m = Marker()
        goal_m.header.frame_id = 'world'
        goal_m.header.stamp = stamp
        goal_m.ns = 'vs_goal'
        goal_m.id = 0
        if str(self.get_parameter('motion_mode').value) == 'goal':
            gx = float(self.get_parameter('goal_x').value)
            gy = float(self.get_parameter('goal_y').value)
            gyaw = float(self.get_parameter('goal_yaw').value)
            goal_m.type = Marker.ARROW
            goal_m.action = Marker.ADD
            goal_m.pose.position.x = gx
            goal_m.pose.position.y = gy
            goal_m.pose.position.z = 0.06
            goal_m.pose.orientation.z = math.sin(gyaw * 0.5)
            goal_m.pose.orientation.w = math.cos(gyaw * 0.5)
            goal_m.scale.x = 0.16
            goal_m.scale.y = 0.025
            goal_m.scale.z = 0.025
            goal_m.color.r, goal_m.color.g, goal_m.color.b, goal_m.color.a = (0.1, 0.95, 0.95, 0.95)
        else:
            goal_m.action = Marker.DELETE
        ma.markers.append(goal_m)
        self.goal_marker_pub.publish(ma)

    def control_loop(self):
        if len(self.poses) < 4 or self.last_odom_stamp is None:
            return

        kp = float(self.get_parameter('kp_gain').value)
        v_wheel_max = float(self.get_parameter('v_wheel_max').value)
        active_count = max(2, min(4, int(self.get_parameter('active_robots').value)))
        active_idx = list(range(active_count))
        p_ref = self.get_p_ref()

        # Tọa độ 4 mâm xoay lệch tâm P_i = [x_i + eps*cos(theta_i), y_i + eps*sin(theta_i)]
        r_points = np.zeros((4, 2), dtype=float)
        thetas = np.zeros(4, dtype=float)
        for idx, name in enumerate(self.robot_names):
            x, y, theta = self.poses[name]
            thetas[idx] = theta
            r_points[idx, 0] = x + self.eps * math.cos(theta)
            r_points[idx, 1] = y + self.eps * math.sin(theta)

        # Bước 1: Khớp Khung Ảo (2D Procrustes)
        xc, yc, theta_c = self.align_virtual_structure(r_points, p_ref, active_idx)
        cos_c, sin_c = math.cos(theta_c), math.sin(theta_c)
        rot_curr = np.array([[cos_c, -sin_c], [sin_c, cos_c]])
        v_curr = np.array([xc, yc]) + (p_ref @ rot_curr.T)

        # Bước 2: Vận tốc dịch chuyển Khung Ảo theo kịch bản
        vx_c, vy_c, omega_c = self.compute_desired_vs_velocity(xc, yc, theta_c)
        self.publish_center_and_goal(xc, yc, theta_c, self.last_odom_stamp)

        # Bước 3: Luật bám Feedforward + P và Input-Output Feedback Linearization tại P_i
        def eval_commands(lam: float):
            xc_n = xc + lam * vx_c * self.dt
            yc_n = yc + lam * vy_c * self.dt
            th_n = theta_c + lam * omega_c * self.dt
            c_n, s_n = math.cos(th_n), math.sin(th_n)
            rot_n = np.array([[c_n, -s_n], [s_n, c_n]])
            v_targets = np.array([xc_n, yc_n]) + (p_ref @ rot_n.T)

            u_tmp = np.zeros(4, dtype=float)
            w_tmp = np.zeros(4, dtype=float)
            max_spd = 0.0

            for idx in active_idx:
                th = thetas[idx]
                v_ff_x = (v_targets[idx, 0] - v_curr[idx, 0]) / self.dt
                v_ff_y = (v_targets[idx, 1] - v_curr[idx, 1]) / self.dt

                vx_p = v_ff_x + kp * (v_curr[idx, 0] - r_points[idx, 0])
                vy_p = v_ff_y + kp * (v_curr[idx, 1] - r_points[idx, 1])

                # Phép biến đổi ngược Feedback Linearization tại điểm lệch tâm epsilon
                u_i = vx_p * math.cos(th) + vy_p * math.sin(th)
                w_i = (-vx_p * math.sin(th) + vy_p * math.cos(th)) / self.eps

                u_tmp[idx] = u_i
                w_tmp[idx] = w_i

                vl = abs(u_i - 0.5 * self.wheel_sep * w_i)
                vr = abs(u_i + 0.5 * self.wheel_sep * w_i)
                max_spd = max(max_spd, vl, vr)

            return max_spd, u_tmp, w_tmp

        # Reachability Clamping: tìm bước dịch lớn nhất lambda in [0, 1] nằm trong vùng với tới của bánh xe
        used_lambda = 1.0
        max_spd, u_cmds, w_cmds = eval_commands(1.0)
        if max_spd > v_wheel_max and (abs(vx_c) > 1e-6 or abs(vy_c) > 1e-6 or abs(omega_c) > 1e-6):
            spd0, u0, w0 = eval_commands(0.0)
            if spd0 >= v_wheel_max:
                used_lambda = 0.0
                max_spd, u_cmds, w_cmds = spd0, u0, w0
            else:
                lo, hi = 0.0, 1.0
                best_u, best_w, best_spd = u0, w0, spd0
                for _ in range(7):
                    mid = 0.5 * (lo + hi)
                    spd_m, u_m, w_m = eval_commands(mid)
                    if spd_m <= v_wheel_max:
                        lo = mid
                        best_spd, best_u, best_w = spd_m, u_m, w_m
                    else:
                        hi = mid
                used_lambda = lo
                max_spd, u_cmds, w_cmds = best_spd, best_u, best_w

        self.last_lambda = used_lambda

        # Global Wheel Scaling: bảo toàn hướng Feedback Linearization khi sai số ban đầu quá lớn
        if max_spd > v_wheel_max:
            scale = v_wheel_max / max_spd
            u_cmds *= scale
            w_cmds *= scale

        for idx, name in enumerate(self.robot_names):
            cmd = Twist()
            if idx in active_idx:
                cmd.linear.x = float(u_cmds[idx])
                cmd.angular.z = float(w_cmds[idx])
            self.cmd_pubs[name].publish(cmd)

    def stop_all_robots(self):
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
