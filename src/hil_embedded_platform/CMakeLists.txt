cmake_minimum_required(VERSION 3.8)
project(hil_embedded_platform)

set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

include_directories(include)

# UDP Bridge library
add_library(udp_bridge SHARED src/pc_nodes/udp_bridge.cpp)
target_include_directories(udp_bridge PUBLIC include)
ament_target_dependencies(udp_bridge
  rclcpp
  rclcpp_components
  std_msgs
  geometry_msgs
  nav_msgs
  visualization_msgs
)

# UDP Bridge executable
add_executable(udp_bridge_node src/pc_nodes/udp_bridge_node.cpp)
target_link_libraries(udp_bridge_node udp_bridge)
ament_target_dependencies(udp_bridge_node rclcpp)

# Install executables
install(TARGETS
  udp_bridge
  udp_bridge_node
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# Install directories
install(DIRECTORY
  launch
  config
  worlds
  firmware
  DESTINATION share/${PROJECT_NAME}/
)

install(DIRECTORY
  include/
  DESTINATION include/${PROJECT_NAME}
)

ament_package()
