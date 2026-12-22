cmake_minimum_required(VERSION 3.20)
project(rusty_bringup)

# Keep dependency discovery independent from user-level *_ROOT env vars (e.g. EIGEN3_ROOT).
set(CMAKE_POLICY_DEFAULT_CMP0144 NEW)

find_package(ament_cmake REQUIRED)
install(DIRECTORY launch config worlds rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/gazebo_balance_startup.py scripts/gazebo_teleop.py DESTINATION lib/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(diagnostic_msgs REQUIRED)
  find_package(gz_plugin_vendor REQUIRED)
  find_package(gz_sim_vendor REQUIRED)
  find_package(gz-plugin REQUIRED COMPONENTS register)
  find_package(gz-sim REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(rusty_controllers REQUIRED)
  add_library(rusty_gazebo_balance_probe SHARED test/gazebo_balance_probe.cpp)
  target_compile_features(rusty_gazebo_balance_probe PRIVATE cxx_std_20)
  target_link_libraries(rusty_gazebo_balance_probe gz-sim::gz-sim gz-plugin::register
    diagnostic_msgs::diagnostic_msgs__rosidl_typesupport_cpp rclcpp::rclcpp
    rusty_controllers::rusty_lqr_controller)
  install(TARGETS rusty_gazebo_balance_probe LIBRARY DESTINATION lib)
  ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/config/gazebo_probe.dsv.in")
endif()
ament_package()
