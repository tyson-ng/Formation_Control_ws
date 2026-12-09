import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Float64MultiArray
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import TransformBroadcaster

def dist(p1, p2):
    return math.hypot(p1[0] - p2[0], p1[1] - p2[1])

def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)

def make_segment_bar(frame_id, stamp, ns, marker_id, p1, p2, z, width, color):
    dx = p2[0] - p1[0]
    dy = p2[1] - p1[1]
    length = math.hypot(dx, dy)
    angle = math.atan2(dy, dx)

    m = Marker()
    m.header.frame_id = frame_id
    m.header.stamp = stamp
    m.ns = ns
    m.id = marker_id
    m.type = Marker.CUBE
    m.action = Marker.ADD
    m.pose.position.x = (p1[0] + p2[0]) * 0.5
    m.pose.position.y = (p1[1] + p2[1]) * 0.5
    m.pose.position.z = z
    m.pose.orientation.z = math.sin(angle * 0.5)
    m.pose.orientation.w = math.cos(angle * 0.5)
    m.scale.x = max(length, 0.001)
    m.scale.y = width
    m.scale.z = 0.004
    m.color.r, m.color.g, m.color.b, m.color.a = color
    return m

class FormationObserverNode(Node):
    def __init__(self):
        super().__init__('formation_observer_node')
        self.poses = {'robot1': None, 'robot2': None, 'robot3': None, 'robot4': None}
        self.tf_broadcaster = TransformBroadcaster(self)

        for name in self.poses:
            self.create_subscription(
                Odometry,
                f'/{name}/odom',
                lambda msg, r=name: self.odom_cb(msg, r),
                10
            )

        self.marker_pub = self.create_publisher(MarkerArray, '/formation/markers', 10)
        self.metrics_pub = self.create_publisher(Float64MultiArray, '/formation/geometry_metrics', 10)
        self.timer = self.create_timer(0.05, self.publish_visuals)

    def odom_cb(self, msg: Odometry, name: str):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.poses[name] = (p.x, p.y, yaw_from_quaternion(q))

        now = msg.header.stamp
        t_base = TransformStamped()
        t_base.header.stamp = now
        t_base.header.frame_id = 'world'
        t_base.child_frame_id = f'{name}/base_link'
        t_base.transform.translation.x = p.x
        t_base.transform.translation.y = p.y
        t_base.transform.translation.z = 0.035
        t_base.transform.rotation = q

        t_lidar = TransformStamped()
        t_lidar.header.stamp = now
        t_lidar.header.frame_id = f'{name}/base_link'
        t_lidar.child_frame_id = f'{name}/lidar_link/lidar'
        t_lidar.transform.translation.z = 0.02875
        t_lidar.transform.rotation.w = 1.0

        self.tf_broadcaster.sendTransform([t_base, t_lidar])

    def publish_visuals(self):
        if any(p is None for p in self.poses.values()):
            return

        order = ['robot1', 'robot2', 'robot4', 'robot3']
        pts = [(self.poses[name][0], self.poses[name][1]) for name in order]

        # Xuất dữ liệu định lượng: 4 cạnh + 2 đường chéo
        edges = [dist(pts[i], pts[(i + 1) % 4]) for i in range(4)]
        diag1 = dist(pts[0], pts[2])
        diag2 = dist(pts[1], pts[3])

        metrics = Float64MultiArray()
        metrics.data = edges + [diag1, diag2]
        self.metrics_pub.publish(metrics)

        ma = MarkerArray()
        now = self.get_clock().now().to_msg()

        # 1. Bốn cạnh bao ngoài (Màu xanh lá, rộng 12mm)
        for i in range(4):
            ma.markers.append(
                make_segment_bar(
                    'world', now, 'rigid_edges', i,
                    pts[i], pts[(i + 1) % 4], 0.042, 0.012, (0.1, 0.85, 0.25, 1.0)
                )
            )

        # 2. Hai đường chéo (Màu cam, rộng 7mm)
        for idx, (a, b) in enumerate([(0, 2), (1, 3)]):
            ma.markers.append(
                make_segment_bar(
                    'world', now, 'rigid_diagonals', 4 + idx,
                    pts[a], pts[b], 0.040, 0.007, (0.95, 0.55, 0.1, 0.95)
                )
            )

        # 3. Tâm hình học đội hình (Chấm đỏ)
        cx = sum(p[0] for p in pts) * 0.25
        cy = sum(p[1] for p in pts) * 0.25
        centroid = Marker()
        centroid.header.frame_id = 'world'
        centroid.header.stamp = now
        centroid.ns = 'centroid'
        centroid.id = 6
        centroid.type = Marker.SPHERE
        centroid.action = Marker.ADD
        centroid.pose.position.x = cx
        centroid.pose.position.y = cy
        centroid.pose.position.z = 0.046
        centroid.pose.orientation.w = 1.0
        centroid.scale.x = centroid.scale.y = centroid.scale.z = 0.024
        centroid.color.r, centroid.color.g, centroid.color.b, centroid.color.a = (0.95, 0.15, 0.15, 1.0)
        ma.markers.append(centroid)

        # 4. Vòng thân xe 110mm & Mũi tên hướng của 4 robot
        for idx, name in enumerate(order):
            rx, ry, ryaw = self.poses[name]

            body = Marker()
            body.header.frame_id = 'world'
            body.header.stamp = now
            body.ns = 'robot_bodies'
            body.id = 7 + idx
            body.type = Marker.CYLINDER
            body.action = Marker.ADD
            body.pose.position.x = rx
            body.pose.position.y = ry
            body.pose.position.z = 0.02
            body.pose.orientation.w = 1.0
            body.scale.x = body.scale.y = 0.11
            body.scale.z = 0.04
            body.color.r, body.color.g, body.color.b, body.color.a = (0.15, 0.55, 0.95, 0.85)
            ma.markers.append(body)

            arrow = Marker()
            arrow.header.frame_id = 'world'
            arrow.header.stamp = now
            arrow.ns = 'robot_headings'
            arrow.id = 11 + idx
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.pose.position.x = rx
            arrow.pose.position.y = ry
            arrow.pose.position.z = 0.048
            arrow.pose.orientation.z = math.sin(ryaw * 0.5)
            arrow.pose.orientation.w = math.cos(ryaw * 0.5)
            arrow.scale.x = 0.09
            arrow.scale.y = 0.015
            arrow.scale.z = 0.015
            arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = (1.0, 1.0, 1.0, 1.0)
            ma.markers.append(arrow)

        self.marker_pub.publish(ma)

def main(args=None):
    rclpy.init(args=args)
    node = FormationObserverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
