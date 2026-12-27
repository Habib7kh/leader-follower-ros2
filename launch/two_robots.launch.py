"""Start the TurtleBot3 world with two robots: /leader and /follower."""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

# name: (x, y) start position in the world
ROBOTS = {
    'leader': (-2.0, -0.5),
    'follower': (-2.0, 0.0),
}

# (topic, ROS type, Gazebo type, direction)
TOPICS = [
    ('scan', 'sensor_msgs/msg/LaserScan', 'gz.msgs.LaserScan', 'GZ_TO_ROS'),
    ('odom', 'nav_msgs/msg/Odometry', 'gz.msgs.Odometry', 'GZ_TO_ROS'),
    ('tf', 'tf2_msgs/msg/TFMessage', 'gz.msgs.Pose_V', 'GZ_TO_ROS'),
    ('imu', 'sensor_msgs/msg/Imu', 'gz.msgs.IMU', 'GZ_TO_ROS'),
    ('joint_states', 'sensor_msgs/msg/JointState', 'gz.msgs.Model', 'GZ_TO_ROS'),
    ('cmd_vel', 'geometry_msgs/msg/TwistStamped', 'gz.msgs.Twist', 'ROS_TO_GZ'),
]


def write_temp(name, text):
    path = os.path.join(tempfile.gettempdir(), name)
    with open(path, 'w') as file:
        file.write(text)
    return path


def robot_model(original, name):
    """Copy the robot model, giving its Gazebo topics the robot's name."""
    changes = [('<topic>%s</topic>' % t, '<topic>%s/%s</topic>' % (name, t))
               for t in ('imu', 'scan', 'cmd_vel', 'joint_states')]
    changes.append(('<odom_topic>odom</odom_topic>',
                    '<odom_topic>%s/odom</odom_topic>' % name))
    changes.append(('<tf_topic>/tf</tf_topic>',
                    '<tf_topic>/%s/tf</tf_topic>' % name))

    changes.append(('<gz_frame_id>base_scan</gz_frame_id>',
                    '<gz_frame_id>%s/base_scan</gz_frame_id>' % name))

    for old, new in changes:
        if old not in original:
            raise RuntimeError('Not found in model.sdf: ' + old)
        original = original.replace(old, new)
    return original


def bridge_config(name):
    """Connect this robot's Gazebo topics to ROS 2 topics."""
    lines = []
    for topic, ros_type, gz_type, direction in TOPICS:
        lines += [
            '- ros_topic_name: "/%s/%s"' % (name, topic),
            '  gz_topic_name: "/%s/%s"' % (name, topic),
            '  ros_type_name: "%s"' % ros_type,
            '  gz_type_name: "%s"' % gz_type,
            '  direction: %s' % direction,
        ]
    return '\n'.join(lines) + '\n'


def bridge_node(node_name, config_path):
    return Node(
        package='ros_gz_bridge', executable='parameter_bridge', name=node_name,
        parameters=[{'config_file': config_path}], output='screen')


def generate_launch_description():
    tb3 = get_package_share_directory('turtlebot3_gazebo')
    gz_launch = os.path.join(
        get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
    world = os.path.join(tb3, 'worlds', 'turtlebot3_world.world')

    with open(os.path.join(tb3, 'models', 'turtlebot3_burger', 'model.sdf')) as f:
        original_model = f.read()

    clock = write_temp('clock_bridge.yaml', '\n'.join([
        '- ros_topic_name: "/clock"',
        '  gz_topic_name: "/clock"',
        '  ros_type_name: "rosgraph_msgs/msg/Clock"',
        '  gz_type_name: "gz.msgs.Clock"',
        '  direction: GZ_TO_ROS',
    ]) + '\n')

    actions = [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
                                  os.path.join(tb3, 'models')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_launch),
            launch_arguments={'gz_args': '-r -s -v2 ' + world,
                              'on_exit_shutdown': 'true'}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_launch),
            launch_arguments={'gz_args': '-g -v2 ',
                              'on_exit_shutdown': 'true'}.items()),
        bridge_node('clock_bridge', clock),
    ]

    for name, (x, y) in ROBOTS.items():
        model = write_temp(name + '.sdf', robot_model(original_model, name))
        config = write_temp(name + '_bridge.yaml', bridge_config(name))
        actions.append(Node(
            package='ros_gz_sim', executable='create', output='screen',
            arguments=['-name', name, '-file', model,
                       '-x', str(x), '-y', str(y), '-z', '0.01']))
        actions.append(bridge_node(name + '_bridge', config))

    return LaunchDescription(actions)
