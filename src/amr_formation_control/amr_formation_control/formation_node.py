import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)

class FormationControllerNode(Node):
    def __init__(self):
        super().__init__('formation_controller_node')

        self.poses = {'robot1': None, 'robot2': None, 'robot3': None, 'robot4': None}

        for name in self.poses:
            self.create_subscription(
                Odometry,
                f'/{name}/odom',
                lambda msg, r=name: self.odom_callback(msg, r),
                10
            )

        self.cmd_pubs = {
            name: self.create_publisher(Twist, f'/{name}/cmd_vel', 10)
            for name in self.poses
        }

        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info('Formation Controller Node da san sang!')

    def odom_callback(self, msg: Odometry, robot_name: str):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.poses[robot_name] = (x, y, yaw)

    def control_loop(self):
        if any(pose is None for pose in self.poses.values()):
            return

        # =====================================================================
        # VIẾT THUẬT TOÁN ĐIỀU KHIỂN ĐỘI HÌNH CỦA BẠN TẠI ĐÂY
        # Ví dụ: x1, y1, yaw1 = self.poses['robot1']
        # =====================================================================
        pass

def main(args=None):
    rclpy.init(args=args)
    node = FormationControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
