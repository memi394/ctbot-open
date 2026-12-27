cmake_minimum_required(VERSION 3.16)
project(ctbot)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf launch config worlds maps routes
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/frontier_explorer.py scripts/safety_watchdog.py scripts/odom_tf_broadcaster.py scripts/global_localizer.py scripts/route_runner.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
