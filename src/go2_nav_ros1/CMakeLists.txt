cmake_minimum_required(VERSION 3.0.2)
project(go2_nav_ros1)

find_package(catkin REQUIRED COMPONENTS
  actionlib
  geometry_msgs
  move_base_msgs
  nav_msgs
  rospy
  sensor_msgs
  std_msgs
  tf
  tf2_ros
  gazebo_msgs
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/gazebo_go2_base.py
  scripts/auto_slam.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY
  config
  docs
  launch
  maps
  rviz
  urdf
  meshes
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
