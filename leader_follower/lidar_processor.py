import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray


class LidarProcessor(Node):
    """Reads /scan and publishes the nearest obstacle: [front, left, right]."""

    def __init__(self):
        super().__init__('lidar_processor')

        # Angles in degrees. They are parameters, so you can change them live.
        self.declare_parameter('front_angle', 25.0)
        self.declare_parameter('side_angle', 90.0)

        # Topic names have no leading "/", so a robot namespace works later.
        self.publisher = self.create_publisher(
            Float32MultiArray, 'obstacle_distances', 10)
        self.subscription = self.create_subscription(
            LaserScan, 'scan', self.scan_callback, qos_profile_sensor_data)

    def scan_callback(self, msg):
        front_limit = self.get_parameter('front_angle').value
        side_limit = self.get_parameter('side_angle').value

        # Start with the maximum range, which means "nothing detected".
        front = left = right = msg.range_max

        for i, distance in enumerate(msg.ranges):
            if distance == -math.inf:      # closer than the sensor can measure
                distance = msg.range_min
            if not math.isfinite(distance) or distance < msg.range_min:
                continue                   # ignore invalid readings

            # Convert to -180..180 degrees: 0 is front, positive is left.
            angle = msg.angle_min + i * msg.angle_increment
            angle = math.degrees(math.atan2(math.sin(angle), math.cos(angle)))

            if abs(angle) <= front_limit:
                front = min(front, distance)
            elif front_limit < angle <= side_limit:
                left = min(left, distance)
            elif -side_limit <= angle < -front_limit:
                right = min(right, distance)

        self.publisher.publish(Float32MultiArray(data=[front, left, right]))
        self.get_logger().info(
            f'front: {front:.2f} m | left: {left:.2f} m | right: {right:.2f} m',
            throttle_duration_sec=1.0)


def main(args=None):
    rclpy.init(args=args)
    node = LidarProcessor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
