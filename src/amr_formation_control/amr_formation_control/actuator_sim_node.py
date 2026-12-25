#!/usr/bin/env python3
from collections import deque
import math
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist


ACTUATOR_PROFILES = {
    'ideal':   {'tau_d': 0.00, 'tau_m': 0.00, 'v_deadband': 0.00, 'a_wheel_max': 100.0},
    'nominal': {'tau_d': 0.05, 'tau_m': 0.05, 'v_deadband': 0.01, 'a_wheel_max': 0.60},
    'stress':  {'tau_d': 0.15, 'tau_m': 0.10, 'v_deadband': 0.02, 'a_wheel_max': 0.60},
}


class ActuatorSimNode(Node):
    def __init__(self):
        super().__init__('actuator_sim_node')

        # --- Cấu hình bộ tham số chuẩn và các tham số cơ điện động cơ ---
        self.declare_parameter('profile', 'nominal')        # ideal | nominal | stress
        self.declare_parameter('wheel_separation', 0.0925)  # Khoảng cách hai bánh xe b (m)
        self.declare_parameter('v_wheel_max', 0.25)         # Giới hạn vận tốc dài mỗi bánh xe (m/s)
        self.declare_parameter('tau_d', 0.05)               # Trễ truyền thông & xử lý (s)
        self.declare_parameter('tau_m', 0.05)               # Hằng số thời gian quán tính bậc nhất (s)
        self.declare_parameter('v_deadband', 0.01)          # Ngưỡng vùng chết ma sát tĩnh mỗi bánh (m/s)
        self.declare_parameter('a_wheel_max', 0.60)         # Gia tốc bánh xe tối đa (m/s^2)

        self.robot_names = ['robot1', 'robot2', 'robot3', 'robot4']
        self.current_profile = None
        self.apply_profile_if_changed()

        # Trạng thái lệnh thô, hàng đợi trễ và vận tốc thực từng bánh (v_L, v_R)
        self.latest_raw_cmd = {name: (0.0, 0.0) for name in self.robot_names}
        self.has_received_cmd = {name: False for name in self.robot_names}
        self.delay_queues = {name: deque() for name in self.robot_names}
        self.wheel_actual = {name: [0.0, 0.0] for name in self.robot_names}

        self.cmd_pubs = {}
        for name in self.robot_names:
            self.create_subscription(
                Twist,
                f'/{name}/cmd_vel_raw',
                lambda msg, r_name=name: self.raw_cmd_cb(msg, r_name),
                10
            )
            self.cmd_pubs[name] = self.create_publisher(Twist, f'/{name}/cmd_vel', 10)

        # Thực thi ở 100 Hz (dt = 0.01 s) để phân giải mịn trễ 0.05 s và quán tính tau_m
        self.dt = 0.01
        self.timer = self.create_timer(self.dt, self.update_loop)
        self.get_logger().info(
            f'Khoi dong Actuator Sim Wrapper 100 Hz (profile={self.current_profile})'
        )

    def apply_profile_if_changed(self):
        """Nạp bộ tham số mẫu khi người dùng đổi tham số profile trực tuyến."""
        profile = str(self.get_parameter('profile').value).lower()
        if profile != self.current_profile and profile in ACTUATOR_PROFILES:
            cfg = ACTUATOR_PROFILES[profile]
            self.set_parameters([
                Parameter('tau_d', Parameter.Type.DOUBLE, float(cfg['tau_d'])),
                Parameter('tau_m', Parameter.Type.DOUBLE, float(cfg['tau_m'])),
                Parameter('v_deadband', Parameter.Type.DOUBLE, float(cfg['v_deadband'])),
                Parameter('a_wheel_max', Parameter.Type.DOUBLE, float(cfg['a_wheel_max'])),
            ])
            self.current_profile = profile
            self.get_logger().info(
                f"Ap dung profile '{profile}': tau_d={cfg['tau_d']}s, tau_m={cfg['tau_m']}s, "
                f"deadband={cfg['v_deadband']}m/s, a_max={cfg['a_wheel_max']}m/s^2"
            )

    def raw_cmd_cb(self, msg: Twist, name: str):
        """Nhận lệnh vận tốc thân xe (u, omega) thô từ bộ điều khiển."""
        self.latest_raw_cmd[name] = (float(msg.linear.x), float(msg.angular.z))
        self.has_received_cmd[name] = True

    def step_wheel_dynamics(self, v_cmd: float, v_act: float, v_db_thresh: float,
                            v_max: float, tau_m: float, a_max: float) -> float:
        """Cập nhật vận tốc thực 1 bánh xe qua vùng chết -> bão hòa -> FOPDT -> giới hạn gia tốc."""
        # 1. Vùng chết ma sát tĩnh
        v_db = 0.0 if abs(v_cmd) < v_db_thresh else v_cmd

        # 2. Bão hòa biên độ vận tốc bánh
        v_sat = max(-v_max, min(v_max, v_db))

        # 3. Đáp ứng quán tính bậc nhất (nghiệm rời rạc chính xác)
        if tau_m <= 1e-6:
            dv_target = v_sat - v_act
        else:
            alpha = 1.0 - math.exp(-self.dt / tau_m)
            dv_target = alpha * (v_sat - v_act)

        # 4. Giới hạn tốc độ biến thiên gia tốc (slew-rate limiter)
        max_dv = a_max * self.dt
        dv = max(-max_dv, min(max_dv, dv_target))
        return max(-v_max, min(v_max, v_act + dv))

    def update_loop(self):
        """Vòng lặp 100 Hz xử lý động lực học truyền động cho 4 robot và xuất /cmd_vel."""
        self.apply_profile_if_changed()

        b = max(float(self.get_parameter('wheel_separation').value), 1e-6)
        v_max = max(float(self.get_parameter('v_wheel_max').value), 1e-6)
        tau_d = max(0.0, float(self.get_parameter('tau_d').value))
        tau_m = max(0.0, float(self.get_parameter('tau_m').value))
        v_deadband = max(0.0, float(self.get_parameter('v_deadband').value))
        a_max = max(1e-3, float(self.get_parameter('a_wheel_max').value))

        delay_steps = int(round(tau_d / self.dt))

        for name in self.robot_names:
            if not self.has_received_cmd[name]:
                continue

            u_raw, w_raw = self.latest_raw_cmd[name]
            v_L_raw = u_raw - 0.5 * b * w_raw
            v_R_raw = u_raw + 0.5 * b * w_raw

            # Hàng đợi FIFO mô phỏng trễ truyền thông & xử lý tau_d
            q = self.delay_queues[name]
            if delay_steps == 0:
                q.clear()
                v_L_del, v_R_del = v_L_raw, v_R_raw
            else:
                q.append((v_L_raw, v_R_raw))
                while len(q) > delay_steps + 1:
                    q.popleft()
                if len(q) <= delay_steps:
                    v_L_del, v_R_del = 0.0, 0.0
                else:
                    v_L_del, v_R_del = q.popleft()

            # Cập nhật động lực học từng bánh trái - phải
            v_L_act = self.step_wheel_dynamics(
                v_L_del, self.wheel_actual[name][0], v_deadband, v_max, tau_m, a_max
            )
            v_R_act = self.step_wheel_dynamics(
                v_R_del, self.wheel_actual[name][1], v_deadband, v_max, tau_m, a_max
            )
            self.wheel_actual[name][0] = v_L_act
            self.wheel_actual[name][1] = v_R_act

            # Quy đổi ngược từ vận tốc hai bánh về lệnh thân xe (u, omega) gửi xuống Gazebo
            out = Twist()
            out.linear.x = float(0.5 * (v_L_act + v_R_act))
            out.angular.z = float((v_R_act - v_L_act) / b)
            self.cmd_pubs[name].publish(out)

    def stop_all_robots(self):
        stop_cmd = Twist()
        for name in self.robot_names:
            if name in self.cmd_pubs:
                self.cmd_pubs[name].publish(stop_cmd)


def main(args=None):
    rclpy.init(args=args)
    node = ActuatorSimNode()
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
