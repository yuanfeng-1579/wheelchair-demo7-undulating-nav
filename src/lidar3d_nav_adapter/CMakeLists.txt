cmake_minimum_required(VERSION 3.8)
project(lidar3d_nav_adapter)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/navigation_guard_node.py scripts/nav2_risk_cloud_node.py
  scripts/slope_aware_scan_filter_node.py scripts/goal_guard_node.py DESTINATION lib/${PROJECT_NAME})
ament_package()
