import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from nav_msgs.srv import GetPlan
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class PathRecorder(Node):
    """Records where the leader drove and shares it when the leader is done."""

    def __init__(self):
        super().__init__('path_recorder')

        # Where the leader starts in the world (same as in the launch file).
        self.declare_parameter('start_x', -2.0)
        self.declare_parameter('start_y', -0.5)
        self.declare_parameter('point_spacing', 0.10)

        self.path = Path()
        self.path.header.frame_id = 'world'
        self.last_point = None
        self.ready = False

        self.path_publisher = self.create_publisher(Path, 'safe_path', 10)
        self.create_subscription(Odometry, 'odom', self.odom_callback, 10)
        self.create_subscription(String, 'status', self.status_callback, 10)
        self.create_service(GetPlan, 'get_safe_path', self.send_path)

    def add_point(self, x, y):
        pose = PoseStamped()
        pose.header.frame_id = 'world'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        self.path.poses.append(pose)
        self.last_point = (x, y)
        self.path_publisher.publish(self.path)

    def odom_callback(self, msg):
        if self.ready:
            return
        # Convert from the leader's own coordinates to world coordinates.
        x = msg.pose.pose.position.x + self.get_parameter('start_x').value
        y = msg.pose.pose.position.y + self.get_parameter('start_y').value
        spacing = self.get_parameter('point_spacing').value

        if (self.last_point is None
                or math.dist((x, y), self.last_point) >= spacing):
            self.add_point(x, y)

    def status_callback(self, msg):
        if msg.data == 'DONE' and not self.ready and len(self.path.poses) > 1:
            self.ready = True
            points = [(p.pose.position.x, p.pose.position.y)
                      for p in self.path.poses]
            length = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
            self.get_logger().info(
                f'Safe path ready: {len(points)} points, {length:.2f} m')

    def send_path(self, request, response):
        # An empty path means "the leader has not finished yet".
        if self.ready:
            response.plan = self.path
        return response


def main(args=None):
    rclpy.init(args=args)
    node = PathRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
