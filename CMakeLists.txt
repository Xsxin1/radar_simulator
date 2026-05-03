cmake_minimum_required(VERSION 3.10)
project(class_simulator)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(auto_aim_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_library(gimbal_controller_plugin SHARED src/gimbal_controller_plugin.cpp)
ament_target_dependencies(gimbal_controller_plugin gazebo_dev gazebo_ros geometry_msgs auto_aim_interfaces rclcpp std_msgs tf2 tf2_ros tf2_geometry_msgs)
target_compile_features(gimbal_controller_plugin PUBLIC cxx_std_17)

add_library(drone_controller_plugin SHARED src/drone_controller_plugin.cpp)
ament_target_dependencies(drone_controller_plugin gazebo_dev gazebo_ros geometry_msgs rclcpp)
target_compile_features(drone_controller_plugin PUBLIC cxx_std_17)

install(TARGETS
  gimbal_controller_plugin
  drone_controller_plugin
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/drone_keyboard_teleop.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  models
  urdf
  worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
