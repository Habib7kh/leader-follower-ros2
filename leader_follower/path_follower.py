import math

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from nav_msgs.srv import GetPlan
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float32MultiArray


class PathFollower(Node):
    """Asks for the leader's safe path, then drives along it."""

    def __init__(self):
        super().__init__('path_follower')

        # Where the follower starts in the world (same as in the launch file).
        self.declare_parameter('start_x', -2.0)
        self.declare_parameter('start_y', 0.0)
        self.declare_parameter('linear_speed', 0.15)
        self.declare_parameter('angular_speed', 0.8)
        self.declare_parameter('lookahead', 0.15)
        self.declare_parameter('stop_distance', 0.45)    # behind the leader
        self.declare_parameter('safety_distance', 0.22)  # obstacle ahead

        self.pose = None             # (x, y, yaw) in world coordinates
        self.front = None
        self.last_scan_time = None
        self.path = []               # list of (x, y)
        self.index = 0
        self.request = None
        self.state = 'WAIT_PATH'     # WAIT_PATH, FOLLOW, BLOCKED or DONE

        self.cmd_publisher = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self.odom_callback, 10)
        self.create_subscription(
            Float32MultiArray, 'obstacle_distances', self.distance_callback, 10)
        self.client = self.create_client(GetPlan, '/leader/get_safe_path')
        self.create_timer(1.0, self.ask_for_path)
        self.create_timer(0.1, self.control_loop)

    def odom_callback(self, msg):
        position = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (position.x + self.get_parameter('start_x').value,
                     position.y + self.get_parameter('start_y').value,
                     yaw)

    def distance_callback(self, msg):
        self.front = msg.data[0]
        self.last_scan_time = self.get_clock().now()

    def ask_for_path(self):
        if self.path or not self.client.service_is_ready():
            return
        if self.request is not None and not self.request.done():
            return                       # still waiting for the last answer
        self.request = self.client.call_async(GetPlan.Request())
        self.request.add_done_callback(self.path_received)

    def path_received(self, future):
        poses = future.result().plan.poses
        if poses and not self.path:
            self.path = [(p.pose.position.x, p.pose.position.y) for p in poses]
            self.get_logger().info(f'Received safe path: {len(poses)} points')

    def send_velocity(self, linear=0.0, angular=0.0):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = float(linear)
        msg.twist.angular.z = float(angular)
        self.cmd_publisher.publish(msg)

    def set_state(self, state):
        if state != self.state:
            self.get_logger().info(f'{self.state} -> {state}')
            self.state = state

    def control_loop(self):
        if not self.path or self.pose is None or self.front is None:
            return
        age = (self.get_clock().now() - self.last_scan_time).nanoseconds / 1e9
        if age > 1.0 or self.state == 'DONE':
            self.send_velocity()
            return

        value = lambda name: self.get_parameter(name).value
        x, y, yaw = self.pose

        # Move on to the next point once we are close to the current one.
        while (self.index < len(self.path) - 1
               and math.dist((x, y), self.path[self.index]) < value('lookahead')):
            self.index += 1
        target = self.path[self.index]

        # Distance still to drive along the path.
        rest = self.path[self.index:]
        remaining = math.dist((x, y), target)
        remaining += sum(math.dist(a, b) for a, b in zip(rest, rest[1:]))

        if remaining < value('stop_distance'):
            self.set_state('DONE')
            self.send_velocity()
            return

        error = math.atan2(target[1] - y, target[0] - x) - yaw
        error = math.atan2(math.sin(error), math.cos(error))
        turn = value('angular_speed')
        angular = max(-turn, min(turn, 2.0 * error))
        linear = value('linear_speed') if abs(error) < 0.4 else 0.0

        # Safety: never drive forward into something close. Turning is allowed.
        if linear > 0.0 and self.front < value('safety_distance'):
            self.set_state('BLOCKED')
            self.send_velocity()
            return

        self.set_state('FOLLOW')
        self.send_velocity(linear, angular)


def main(args=None):
    # Handle Ctrl+C ourselves, so we can stop the robot before closing.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = PathFollower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.send_velocity()     # stop the robot
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
