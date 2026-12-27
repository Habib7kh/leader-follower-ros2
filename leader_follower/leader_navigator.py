import math

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float32MultiArray, String


class LeaderNavigator(Node):
    """Drives to a goal (using odometry) and avoids obstacles (using LiDAR)."""

    def __init__(self):
        super().__init__('leader_navigator')

        # The goal is measured in metres from where the robot started.
        self.declare_parameter('goal_x', 3.8)
        self.declare_parameter('goal_y', 1.0)
        self.declare_parameter('linear_speed', 0.15)
        self.declare_parameter('angular_speed', 0.6)
        self.declare_parameter('safe_distance', 0.40)
        self.declare_parameter('goal_tolerance', 0.15)

        self.pose = None             # (x, y, yaw)
        self.distances = None        # (front, left, right)
        self.last_scan_time = None
        self.state = 'GO'            # GO, AVOID, ESCAPE or DONE
        self.turn_direction = 1.0    # +1 turns left, -1 turns right
        self.escape_start = None
        self.current_goal = None

        self.cmd_publisher = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.status_publisher = self.create_publisher(String, 'status', 10)
        self.create_subscription(Odometry, 'odom', self.odom_callback, 10)
        self.create_subscription(
            Float32MultiArray, 'obstacle_distances', self.distance_callback, 10)
        self.create_timer(0.1, self.control_loop)   # 10 times per second

    def odom_callback(self, msg):
        position = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (position.x, position.y, yaw)

    def distance_callback(self, msg):
        self.distances = tuple(msg.data)
        self.last_scan_time = self.get_clock().now()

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
        # Tell other nodes what the leader is doing (GO, AVOID, ESCAPE, DONE).
        self.status_publisher.publish(String(data=self.state))

        # Safety: do not move without fresh sensor data.
        if self.pose is None or self.distances is None:
            return
        age = (self.get_clock().now() - self.last_scan_time).nanoseconds / 1e9
        if age > 1.0:
            self.send_velocity()
            return

        value = lambda name: self.get_parameter(name).value
        goal = (value('goal_x'), value('goal_y'))
        speed = value('linear_speed')
        turn = value('angular_speed')
        safe = value('safe_distance')

        if goal != self.current_goal:
            self.current_goal = goal
            self.set_state('GO')

        x, y, yaw = self.pose
        front, left, right = self.distances
        goal_distance = math.hypot(goal[0] - x, goal[1] - y)

        if self.state == 'DONE' or goal_distance < value('goal_tolerance'):
            self.set_state('DONE')
            self.send_velocity()
            return

        blocked = front < safe and front < goal_distance

        if self.state != 'AVOID' and blocked:
            # Choose the freer side once, and keep it until the way is clear.
            self.turn_direction = 1.0 if left > right else -1.0
            self.set_state('AVOID')

        if self.state == 'AVOID':
            if front > safe + 0.15:
                self.escape_start = (x, y)
                self.set_state('ESCAPE')
            else:
                self.send_velocity(0.0, self.turn_direction * turn)
                return

        # Push gently away from anything very close on either side.
        side_correction = 0.0
        if left < 0.28:
            side_correction -= 0.5
        if right < 0.28:
            side_correction += 0.5

        if self.state == 'ESCAPE':
            # Drive straight a little, to get past the obstacle.
            travelled = math.hypot(x - self.escape_start[0],
                                   y - self.escape_start[1])
            if travelled < 0.35:
                self.send_velocity(speed, side_correction)
                return
            self.set_state('GO')

        # GO: turn towards the goal and drive.
        error = math.atan2(goal[1] - y, goal[0] - x) - yaw
        error = math.atan2(math.sin(error), math.cos(error))
        angular = max(-turn, min(turn, 1.5 * error)) + side_correction
        linear = speed if abs(error) < 0.5 else 0.0
        self.send_velocity(linear, angular)


def main(args=None):
    # Handle Ctrl+C ourselves, so we can stop the robot before closing.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = LeaderNavigator()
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
