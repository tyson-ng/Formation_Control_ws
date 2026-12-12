#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import TransformStamped, PoseStamped
from std_msgs.msg import Float64MultiArray
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster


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


def compute_rectangle_metrics(pts):
    """Tính 4 cạnh bao (L, W, L, W) và 2 đường chéo."""
    edges = [dist(pts[i], pts[(i + 1) % 4]) for i in range(4)]
    diag1 = dist(pts[0], pts[2])
    diag2 = dist(pts[1], pts[3])
    return edges + [diag1, diag2]


class FormationObserverNode(Node):
    def __init__(self):
        super().__init__('formation_observer_node')

        self.declare_parameter('epsilon', 0.03)
        self.declare_parameter('length', 0.40)
        self.declare_parameter('width', 0.30)
        self.declare_parameter('clear_paths', False)

        self.poses = {'robot1': None, 'robot2': None, 'robot3': None, 'robot4': None}
        self.last_odom_stamp = None
        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)

        static_tfs = []
        for name in self.poses:
            t_lidar = TransformStamped()
            t_lidar.header.frame_id = f'{name}/base_link'
            t_lidar.child_frame_id = f'{name}/lidar_link/lidar'
            t_lidar.transform.translation.z = 0.02875
            t_lidar.transform.rotation.w = 1.0
            static_tfs.append(t_lidar)
        self.static_tf_broadcaster.sendTransform(static_tfs)

        self.path_pubs = {}
        self.robot_paths = {}
        self.last_path_pts = {}
        self.max_path_points = 2000

        for name in self.poses:
            self.create_subscription(
                Odometry,
                f'/{name}/odom',
                lambda msg, r=name: self.odom_cb(msg, r),
                10
            )
            self.path_pubs[name] = self.create_publisher(Path, f'/{name}/path', 10)
            p_msg = Path()
            p_msg.header.frame_id = 'world'
            self.robot_paths[name] = p_msg
            self.last_path_pts[name] = None

        self.marker_pub = self.create_publisher(MarkerArray, '/formation/markers', 10)
        self.metrics_pub = self.create_publisher(Float64MultiArray, '/formation/geometry_metrics', 10)
        self.timer = self.create_timer(0.05, self.publish_visuals)

    def odom_cb(self, msg: Odometry, name: str):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.poses[name] = (p.x, p.y, yaw_from_quaternion(q))
        self.last_odom_stamp = msg.header.stamp

        t_base = TransformStamped()
        t_base.header.stamp = msg.header.stamp
        t_base.header.frame_id = 'world'
        t_base.child_frame_id = f'{name}/base_link'
        t_base.transform.translation.x = p.x
        t_base.transform.translation.y = p.y
        t_base.transform.translation.z = 0.035
        t_base.transform.rotation = q

        self.tf_broadcaster.sendTransform(t_base)

    def publish_visuals(self):
        if any(p is None for p in self.poses.values()) or self.last_odom_stamp is None:
            return

        if bool(self.get_parameter('clear_paths').value):
            for name in self.poses:
                self.robot_paths[name].poses.clear()
                self.last_path_pts[name] = None
            self.set_parameters([Parameter('clear_paths', Parameter.Type.BOOL, False)])

        eps = float(self.get_parameter('epsilon').value)
        L = float(self.get_parameter('length').value)
        W = float(self.get_parameter('width').value)
        diag_ref = math.hypot(L, W)
        ref_lengths = [L, W, L, W, diag_ref, diag_ref]

        order = ['robot1', 'robot2', 'robot3', 'robot4']

        o_pts = [(self.poses[name][0], self.poses[name][1]) for name in order]
        p_pts = [
            (
                self.poses[name][0] + eps * math.cos(self.poses[name][2]),
                self.poses[name][1] + eps * math.sin(self.poses[name][2]),
            )
            for name in order
        ]

        p_metrics = compute_rectangle_metrics(p_pts)
        o_metrics = compute_rectangle_metrics(o_pts)
        p_errors_mm = [(d - ref) * 1000.0 for d, ref in zip(p_metrics, ref_lengths)]
        rms_err_mm = math.sqrt(sum(e * e for e in p_errors_mm) / 6.0)

        metrics = Float64MultiArray()
        metrics.data = p_metrics + o_metrics + p_errors_mm + [rms_err_mm]
        self.metrics_pub.publish(metrics)

        now = self.last_odom_stamp
        cx = sum(p[0] for p in p_pts) * 0.25
        cy = sum(p[1] for p in p_pts) * 0.25

        # Phát TF world -> formation_center
        t_center = TransformStamped()
        t_center.header.stamp = now
        t_center.header.frame_id = 'world'
        t_center.child_frame_id = 'formation_center'
        t_center.transform.translation.x = float(cx)
        t_center.transform.translation.y = float(cy)
        t_center.transform.translation.z = 0.0
        t_center.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t_center)

        # Cập nhật và xuất bản quỹ đạo riêng từng xe (/robot1/path .. /robot4/path)
        for name in order:
            rx, ry, ryaw = self.poses[name]
            last_pt = self.last_path_pts[name]
            if last_pt is None or math.hypot(rx - last_pt[0], ry - last_pt[1]) >= 0.005:
                ps = PoseStamped()
                ps.header.stamp = now
                ps.header.frame_id = 'world'
                ps.pose.position.x = float(rx)
                ps.pose.position.y = float(ry)
                ps.pose.position.z = 0.008
                ps.pose.orientation.z = math.sin(ryaw * 0.5)
                ps.pose.orientation.w = math.cos(ryaw * 0.5)
                self.robot_paths[name].poses.append(ps)
                if len(self.robot_paths[name].poses) > self.max_path_points:
                    self.robot_paths[name].poses.pop(0)
                self.last_path_pts[name] = (rx, ry)

            self.robot_paths[name].header.stamp = now
            self.path_pubs[name].publish(self.robot_paths[name])

        ma = MarkerArray()

        for i in range(4):
            ma.markers.append(
                make_segment_bar(
                    'world', now, 'rigid_edges', i,
                    p_pts[i], p_pts[(i + 1) % 4], 0.042, 0.012, (0.1, 0.85, 0.25, 1.0)
                )
            )

        for idx, (a, b) in enumerate([(0, 2), (1, 3)]):
            ma.markers.append(
                make_segment_bar(
                    'world', now, 'rigid_diagonals', 4 + idx,
                    p_pts[a], p_pts[b], 0.040, 0.007, (0.95, 0.55, 0.1, 0.95)
                )
            )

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

        robot_styles = [
            ('R1', (0.15, 0.55, 0.95, 0.95),  0.075),
            ('R2', (0.00, 0.80, 0.75, 0.95),  0.075),
            ('R3', (0.85, 0.25, 0.85, 0.95), -0.075),
            ('R4', (1.00, 0.60, 0.10, 0.95), -0.075),
        ]

        for idx, name in enumerate(order):
            rx, ry, ryaw = self.poses[name]
            px, py = p_pts[idx]
            label_text, body_color, y_offset = robot_styles[idx]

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
            body.color.r, body.color.g, body.color.b, body.color.a = body_color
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

            pin = Marker()
            pin.header.frame_id = 'world'
            pin.header.stamp = now
            pin.ns = 'turntable_pins'
            pin.id = 15 + idx
            pin.type = Marker.CYLINDER
            pin.action = Marker.ADD
            pin.pose.position.x = px
            pin.pose.position.y = py
            pin.pose.position.z = 0.046
            pin.pose.orientation.w = 1.0
            pin.scale.x = pin.scale.y = 0.016
            pin.scale.z = 0.010
            pin.color.r, pin.color.g, pin.color.b, pin.color.a = (1.0, 0.85, 0.0, 1.0)
            ma.markers.append(pin)

            label = Marker()
            label.header.frame_id = 'world'
            label.header.stamp = now
            label.ns = 'robot_labels'
            label.id = 19 + idx
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x = rx
            label.pose.position.y = ry + y_offset
            label.pose.position.z = 0.080
            label.pose.orientation.w = 1.0
            label.scale.z = 0.036
            label.color.r, label.color.g, label.color.b, label.color.a = (1.0, 1.0, 1.0, 1.0)
            label.text = label_text
            ma.markers.append(label)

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
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
