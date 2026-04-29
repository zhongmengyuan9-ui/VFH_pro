cmake_minimum_required(VERSION 3.8)
project(mower_vfh_plus)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

add_executable(vfh_plus_node src/vfh_plus_node.cpp)

ament_target_dependencies(vfh_plus_node
  rclcpp
  sensor_msgs
  geometry_msgs
  nav_msgs
)

install(TARGETS
  vfh_plus_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
