#!/bin/bash

echo "Killing all ROS processes..."
pkill -9 -f "roscore\|roslaunch\|rosmaster\|rosout\|rviz\|move_base\|amcl\|map_server\|fake_"
sleep 3

export ROS_HOME=/home/heu401/nav_robot_dog/.ros
source /opt/ros/noetic/setup.bash
source /home/heu401/nav_robot_dog/devel/setup.bash

echo "Starting fake_bringup..."
roslaunch go2_nav_ros1 fake_bringup.launch &
sleep 5

echo "Starting navigation..."
roslaunch go2_nav_ros1 navigation.launch &
sleep 5

echo "Starting rviz..."
roslaunch go2_nav_ros1 rviz.launch
