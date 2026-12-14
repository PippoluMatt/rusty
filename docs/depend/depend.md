# ROS 2 Lyrical dependencies

Run `rosdep install --from-paths src --ignore-src -r -y` after sourcing Lyrical.
The Gazebo balance trial uses `ros_gz_sim`, `ros_gz_bridge`, `ros_gz_interfaces`,
`gz_ros2_control`, `controller_manager`, `controller_manager_msgs`,
`diff_drive_controller` and `joint_state_broadcaster`. The ROS tools use
`robot_state_publisher`, `joint_state_publisher_gui`, `xacro`, `rviz2`,
`teleop_twist_keyboard` and `rosbag2` for recordings.

The Rusty controller builds against `controller_interface`, `hardware_interface`,
`pluginlib`, `rclcpp`, `rclcpp_lifecycle`, `realtime_tools`, `sensor_msgs`, `tf2`,
`urdf`, `diagnostic_msgs` and `std_srvs`. The coordinator also uses `rclpy`,
`ament_index_python`, `geometry_msgs`, `rosgraph_msgs`, `std_msgs` and PyYAML.
With testing enabled, install `ament_cmake_gtest`, `gz_sim_vendor` and
`gz_plugin_vendor` for the controller tests and Gazebo probe.

The offline gain derivation and timing check require NumPy and PyYAML
(`python3-numpy`, `python3-yaml`). See the [build and trial instructions](../../src/rusty_bringup/README.md).
