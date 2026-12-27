# leader_follower

Two TurtleBot3 Burger robots in Gazebo. The leader avoids obstacles on its way to a goal
and records its path; the follower then requests that path and drives along it.

![RViz: safe path and both LiDAR scans](images/rviz.png)

Demo video (3x speed): [docs/demo_3x.mp4](docs/demo_3x.mp4)

## Architecture

![Architecture](images/architecture.png)

The system uses topics, a service (`get_safe_path`) and TF2.

## Requirements

Ubuntu 24.04, ROS 2 Jazzy, `ros-jazzy-desktop`, `ros-jazzy-turtlebot3-gazebo`.

## Build

Clone this repository into `~/ros2_ws/src/`, then:

    cd ~/ros2_ws
    colcon build --symlink-install
    source install/setup.bash

## Run

    ros2 launch leader_follower project.launch.py

Options: `start_delay:=30.0` (seconds before the leader starts), `rviz:=false`.
Close and launch again before each new run.

## Change parameters while running

    ros2 param set /leader/leader_navigator linear_speed 0.10
    ros2 param set /leader/leader_navigator safe_distance 0.50
    ros2 param set /follower/path_follower stop_distance 0.7

Numbers for these parameters need a decimal point.

## Obstacle test

After the leader has left the start, place a box on the path:

    ros2 run ros_gz_sim create -name box -x -1.5 -y -0.42 -z 0.15 -string "<sdf version='1.9'><model name='box'><static>true</static><link name='l'><collision name='c'><geometry><box><size>0.1 0.1 0.3</size></box></geometry></collision><visual name='v'><geometry><box><size>0.1 0.1 0.3</size></box></geometry></visual></link></model></sdf>"

The follower stops in front of it. Remove the box in Gazebo (Entity Tree, right-click,
Remove) and the follower continues.

## Results

| Obstacle: follower stops | Obstacle removed: follower continues |
|---|---|
| ![stop](images/obstacle_stop.png) | ![go](images/obstacle_removed.png) |

![rqt_graph](images/rqt_graph.png)

![Leader log](images/leader_log.png)

![Service](images/service_info.png)
