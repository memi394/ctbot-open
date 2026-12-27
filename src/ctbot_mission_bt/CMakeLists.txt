cmake_minimum_required(VERSION 3.16)
project(ctbot_mission_bt)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(ctbot_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_behavior_tree REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(yaml-cpp REQUIRED)

add_executable(mission_bt_node
  src/mission_node.cpp
  src/nodes/route_control_nodes.cpp
  src/nodes/navigate_to_start.cpp
  src/nodes/build_route_path.cpp
  src/nodes/follow_route_path.cpp
  src/nodes/recover_to_next_node.cpp
  src/nodes/waypoint_nodes.cpp
)

target_include_directories(mission_bt_node PRIVATE
  include
)

ament_target_dependencies(mission_bt_node
  ament_index_cpp
  behaviortree_cpp
  ctbot_interfaces
  geometry_msgs
  nav2_behavior_tree
  nav2_msgs
  nav_msgs
  rclcpp
  rclcpp_action
  std_msgs
  tf2
  tf2_ros
)

# nav2_behavior_tree eski usul ament export kullanıyor; hedef kütüphaneyi
# açıkça bağla.
target_link_libraries(mission_bt_node
  ${nav2_behavior_tree_LIBRARIES}
  yaml-cpp
)

install(TARGETS mission_bt_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY behavior_trees launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
