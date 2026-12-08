cmake_minimum_required(VERSION 3.5)
project(gazebo_simulation_demo)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# Include directories
include_directories(include)

# Source files
add_subdirectory(src)

# Install
install(
  DIRECTORY launch config worlds models
  DESTINATION share/${PROJECT_NAME}
)

ament_package()