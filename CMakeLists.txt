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
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

add_library(gimbal_controller_plugin SHARED src/gimbal_controller_plugin.cpp)
ament_target_dependencies(gimbal_controller_plugin gazebo_dev gazebo_ros geometry_msgs auto_aim_interfaces rclcpp sensor_msgs std_msgs tf2_ros)
target_include_directories(gimbal_controller_plugin PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_compile_features(gimbal_controller_plugin PUBLIC cxx_std_17)

add_library(drone_controller_plugin SHARED src/drone_controller_plugin.cpp)
ament_target_dependencies(drone_controller_plugin gazebo_dev gazebo_ros geometry_msgs rclcpp)
target_compile_features(drone_controller_plugin PUBLIC cxx_std_17)

add_library(laser_detector_glow_plugin SHARED src/laser_detector_glow_plugin.cpp)
ament_target_dependencies(laser_detector_glow_plugin gazebo_dev gazebo_ros rclcpp std_msgs)
target_compile_features(laser_detector_glow_plugin PUBLIC cxx_std_17)

add_library(ground_truth_pose_plugin SHARED src/ground_truth_pose_plugin.cpp)
ament_target_dependencies(ground_truth_pose_plugin gazebo_dev gazebo_ros geometry_msgs rclcpp visualization_msgs)
target_compile_features(ground_truth_pose_plugin PUBLIC cxx_std_17)

add_library(rmua19_controller_plugin SHARED src/rmua19_controller_plugin.cpp)
ament_target_dependencies(rmua19_controller_plugin gazebo_dev gazebo_ros geometry_msgs rclcpp)
target_compile_features(rmua19_controller_plugin PUBLIC cxx_std_17)

install(TARGETS
  gimbal_controller_plugin
  drone_controller_plugin
  laser_detector_glow_plugin
  ground_truth_pose_plugin
  rmua19_controller_plugin
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/drone_keyboard_teleop.py
  scripts/laser_detector_glow_gui.py
  scripts/rmua19_keyboard_teleop.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  models
  urdf
  worlds
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_position_pid_controller
    test/test_position_pid_controller.cpp
  )
  target_include_directories(test_position_pid_controller PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  target_compile_features(test_position_pid_controller PUBLIC cxx_std_17)
endif()

ament_package()
