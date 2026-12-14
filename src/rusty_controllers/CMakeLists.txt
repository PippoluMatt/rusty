cmake_minimum_required(VERSION 3.20)
project(rusty_controllers)

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(urdf REQUIRED)

add_library(rusty_lqr_controller SHARED src/rusty_lqr_controller.cpp src/balance_control.cpp)
target_compile_features(rusty_lqr_controller PUBLIC cxx_std_20)
target_include_directories(rusty_lqr_controller PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")
target_link_libraries(rusty_lqr_controller PUBLIC controller_interface::controller_interface
  sensor_msgs::sensor_msgs__rosidl_typesupport_cpp PRIVATE
  diagnostic_msgs::diagnostic_msgs__rosidl_typesupport_cpp hardware_interface::hardware_interface
  pluginlib::pluginlib rclcpp::rclcpp rclcpp_lifecycle::rclcpp_lifecycle
  realtime_tools::realtime_tools std_srvs::std_srvs__rosidl_typesupport_cpp tf2::tf2 urdf::urdf)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(rusty_lqr_controller PRIVATE -Wall -Wextra -Wpedantic)
endif()
pluginlib_export_plugin_description_file(controller_interface rusty_controllers.xml)
install(TARGETS rusty_lqr_controller EXPORT export_rusty_lqr_controller LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(PROGRAMS scripts/derive_lqr_gains.py DESTINATION lib/${PROJECT_NAME})
ament_export_targets(export_rusty_lqr_controller HAS_LIBRARY_TARGET)
ament_export_dependencies(controller_interface sensor_msgs)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_balance_control test/test_balance_control.cpp src/balance_control.cpp)
  target_compile_features(test_balance_control PRIVATE cxx_std_20)
  target_include_directories(test_balance_control PRIVATE src)
endif()
ament_package()
