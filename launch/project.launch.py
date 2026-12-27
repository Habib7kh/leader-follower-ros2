"""Start the whole project: two robots, all the nodes and RViz."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Start positions (the same as in two_robots.launch.py)
STARTS = {'leader': (-2.0, -0.5), 'follower': (-2.0, 0.0)}


def node(executable, robot, parameters=None):
    return Node(package='leader_follower', executable=executable,
                namespace=robot, output='screen',
                parameters=parameters or [])


def generate_launch_description():
    share = get_package_share_directory('leader_follower')
    urdf = os.path.join(get_package_share_directory('turtlebot3_gazebo'),
                        'urdf', 'turtlebot3_burger.urdf')
    with open(urdf) as file:
        robot_description = file.read()

    actions = [
        # Seconds to wait before the leader starts, so the windows can open.
        DeclareLaunchArgument('start_delay', default_value='15.0'),
        DeclareLaunchArgument('rviz', default_value='true'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(share, 'launch', 'two_robots.launch.py'))),
        node('lidar_processor', 'leader'),
        node('path_recorder', 'leader'),
        node('lidar_processor', 'follower'),
        node('path_follower', 'follower'),
        TimerAction(period=LaunchConfiguration('start_delay'),
                    actions=[node('leader_navigator', 'leader')]),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(share, 'rviz', 'view.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]

    for robot, (x, y) in STARTS.items():
        actions.append(node('odom_to_tf', robot,
                            [{'start_x': x, 'start_y': y}]))
        actions.append(Node(
            package='robot_state_publisher',
            executable='robot_state_publisher', namespace=robot,
            parameters=[{'robot_description': robot_description,
                         'frame_prefix': robot + '/',
                         'use_sim_time': True}]))

    return LaunchDescription(actions)
