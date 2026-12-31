cmake_minimum_required(VERSION 3.0.2)
project(crsf_ros)

find_package(catkin REQUIRED COMPONENTS rospy std_msgs geometry_msgs sensor_msgs)
catkin_python_setup()
catkin_package()

catkin_install_python(PROGRAMS scripts/crsf_node scripts/rc_manual_node scripts/cmd_vel_arbiter
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
