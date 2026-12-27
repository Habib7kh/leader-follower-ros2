import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


class OdomToTf(Node):
    """Publishes TF2 frames so RViz knows where this robot is."""

    def __init__(self):
        super().__init__('odom_to_tf')
        self.declare_parameter('start_x', 0.0)
        self.declare_parameter('start_y', 0.0)
        self.robot = self.get_namespace().strip('/')

        # Fixed frame: where this robot's odometry starts in the world.
        start = TransformStamped()
        start.header.frame_id = 'world'
        start.child_frame_id = f'{self.robot}/odom'
        start.transform.translation.x = self.get_parameter('start_x').value
        start.transform.translation.y = self.get_parameter('start_y').value
        self.static_broadcaster = StaticTransformBroadcaster(self)
        self.static_broadcaster.sendTransform(start)

        self.broadcaster = TransformBroadcaster(self)
        self.create_subscription(Odometry, 'odom', self.odom_callback, 10)

    def odom_callback(self, msg):
        transform = TransformStamped()
        transform.header.stamp = msg.header.stamp
        transform.header.frame_id = f'{self.robot}/odom'
        transform.child_frame_id = f'{self.robot}/base_footprint'
        position = msg.pose.pose.position
        transform.transform.translation.x = position.x
        transform.transform.translation.y = position.y
        transform.transform.translation.z = position.z
        transform.transform.rotation = msg.pose.pose.orientation
        self.broadcaster.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = OdomToTf()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
