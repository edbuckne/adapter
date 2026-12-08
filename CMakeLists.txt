cmake_minimum_required(VERSION 3.8)
project(adapter)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ros_robot_controller_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(joint_state_publisher
  src/joint_state_publisher.cpp
)

add_executable(joint_controller 
  src/joint_controller.cpp
)

add_executable(gripper_bridge_node 
  src/gripper_bridge_node.cpp
)

target_compile_features(joint_controller PUBLIC cxx_std_17)

ament_target_dependencies(joint_state_publisher
  rclcpp
  sensor_msgs
  ros_robot_controller_msgs
)

ament_target_dependencies(joint_controller
  rclcpp
  trajectory_msgs
  ros_robot_controller_msgs
  std_srvs
)

ament_target_dependencies(gripper_bridge_node
  rclcpp
  trajectory_msgs
  ros_robot_controller_msgs
)

install(TARGETS
  joint_state_publisher
  joint_controller
  gripper_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
    DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
)

ament_package()
