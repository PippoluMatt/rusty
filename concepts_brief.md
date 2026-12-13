# Rusty LQR balancing controller

- **Author** PippoluMatt
- **Date** 2026-12-12

## Overview

Rusty needs to balance while standing, driving, and turning. The standard ROS 2 Lyrical `diff_drive_controller` will receive `TwistStamped` commands, generate left and right wheel speed references, and publish encoder-based odometry. A downstream C++ controller will track the requested movement with PI and dynamic feedforward, use IMU and encoder feedback to balance with LQR, and command both wheel torques.

The first test will use Gazebo with `ros2_control`, `teleop_twist_keyboard` for manual driving, and RViz2 for odometry and transform inspection. Nav2 integration is deferred. Its future input will use the same stamped velocity contract. [Lyrical diff-drive interface](https://control.ros.org/lyrical/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html#ros-2-interfaces) · [Keyboard teleoperation](https://github.com/ros2/teleop_twist_keyboard#readme)

## Analysis

### Controller chain and encoder feedback

The stock controller derives its command and feedback handles from the same configured wheel names. The balancing plugin should export a velocity reference and an encoder state under each matching wheel prefix. It needs exclusive control of the two physical `effort` interfaces. At startup it should supply valid encoder feedback and start from a zero movement demand. The current controller scaffold needs the chainable controller API and plugin export. The normal `colcon list --base-paths src` workflow currently omits the root-level scaffold. [Installed diff-drive version source](https://raw.githubusercontent.com/ros-controls/ros2_controllers/6.11.0/diff_drive_controller/src/diff_drive_controller.cpp#L68-L95) · [Controller scaffold](rusty_controllers/include/rusty_controllers/rusty_lqr_controller.hpp) · [Workspace checks](README.md)

A local 100 Hz test on controller manager 6.14.0 used a stock chainable PID and two mock joints in place of the future balance controller. Group activation succeeded. A 0.02 m/s command generated 0.4 rad/s references for both wheels. Independent mock encoder readings at 0.1 rad/s produced 0.005 m/s odometry. When messages stopped, the wheel references went to zero. The manager ran the downstream PID before diff drive in each observed update, so a new reference could reach the PID one update later. Carry native chaining into Gazebo and measure both command and feedback timing with the actual plugin. The repo's manager target is 500 Hz. [Controller manager ordering](https://raw.githubusercontent.com/ros-controls/ros2_control/6.14.0/controller_manager/src/controller_manager.cpp#L4693-L4729) · [Manager rate configuration](src/rusty_bringup/config/rusty_controllers.yaml)

### Movement and balance

Use one controller to calculate both wheel torques. The proposed design uses an outer PI on longitudinal speed to correct the motion request. A model of the robot maps the requested acceleration to a lean reference and feedforward torque. The LQR corrects the measured body pitch, pitch rate, and longitudinal state around that reference. A differential torque tracks turning. The design must define how the PI, feedforward, and LQR share speed feedback and specify the yaw tracking law.

Reserve torque for balance before distributing the available effort to longitudinal tracking and yaw. Use the achievable effort to prevent the PI integrator from accumulating an error it cannot correct while the command is limited. Derive and record the gains from the robot model and effective sample period. Check encoder and pitch signs against Gazebo ground truth. The two joints turn about `+Y` and their encoders measure rotation relative to the pitching chassis. The current 1 rad/s joint limit is below the keyboard's default straight and turning demands at Rusty's nominal geometry. Set initial movement limits that leave room for balance. Keep the new control update allocation-free and nonblocking. [Wheel and IMU axes](src/rusty_description/urdf/rusty.urdf.xacro) · [Joint limits](src/rusty_description/urdf/assemblies/wheels.urdf) · [Wheel geometry](src/rusty_mujoco/README.md)

### Gazebo startup and fault behavior

The current launch expands an Xacro with neither Gazebo nor `ros2_control` tags. The standalone control fragment uses mock hardware and has an unmatched XML tag. The current Gazebo world also lacks an IMU system, and the local Lyrical installation lacks `gz_ros2_control`. The first simulation milestone needs a working effort and encoder path, a Gazebo IMU, the controller spawners, a joint-state broadcaster, and a repeatable upright start and reset. Confirm that the IMU reports tilt relative to gravity even when the robot is spawned tilted. Gazebo can report orientation relative to the starting pose, and the stock control bridge copies scalar IMU fields without a source timestamp. The design needs a way to know when a coherent IMU sample is valid and how old it is. [Current Gazebo launch](src/rusty_bringup/launch/rusty_gazebo.launch.xml) · [Control fragment](src/rusty_description/urdf/rusty.ros2_control.xacro) · [Gazebo integration](https://control.ros.org/lyrical/doc/gz_ros2_control/doc/index.html) · [Gazebo IMU orientation reference](https://github.com/gazebosim/gz-sim/blob/gz-sim10/src/systems/imu/Imu.cc#L206-L236) · [IMU state forwarding](https://raw.githubusercontent.com/ros-controls/gz_ros2_control/lyrical/gz_ros2_control/src/gz_system.cpp#L136-L186)

- **Command timeout** The stock controller brings movement references to zero. Balance remains active while the robot comes to rest. Share Gazebo's clock between the controllers and stamped keyboard commands, and document the resolved `cmd_vel` topic. Verify timeout by sending a nonzero command and then letting it expire. Keyboard exit normally sends a fresh zero command. [Stock timeout handling](https://raw.githubusercontent.com/ros-controls/ros2_controllers/6.11.0/diff_drive_controller/src/diff_drive_controller.cpp#L98-L140) · [Keyboard publisher](https://github.com/ros2/teleop_twist_keyboard/blob/rolling/teleop_twist_keyboard.py)
- **Tilt cutoff** When the trip limit is exceeded, both applied wheel torques must go to zero. The proposed behavior keeps the fault active until deliberate rearming from a valid upright state, clears the PI and reference history, and requires a fresh command to resume driving. The design should specify the same zero-effort behavior for loss of required sensor data and verify it during deactivation. Check the applied Gazebo joint effort and expose transitions outside the real-time loop. [Repository safety guidance](AGENTS.md) · [Gazebo effort and joint hold behavior](https://control.ros.org/lyrical/doc/gz_ros2_control/doc/index.html)

## Goals vs. Non-Goals

- **Goals** Verify standing balance, disturbance recovery, straight motion and turning, controlled stopping after command timeout, and tilt cutoff in Gazebo. Keep the standard diff-drive controller upstream and use measured encoder odometry. Support manual driving through stamped keyboard commands.
- **Non-goals** Nav2 bringup and physical robot deployment are deferred.

## Alternatives Weighed

- Two independent wheel PIs handle speed tracking. Rusty needs shared pitch feedback and a single allocation of torque across both wheel limits, so the proposed plugin owns both efforts.
- Calculating wheel references again from `cmd_vel_out` would duplicate differential-drive kinematics and add a topic handoff. Native chaining is the first choice after the mock test. If its Gazebo timing proves unsuitable, evaluate a hardware-side interface adapter. A separate encoder odometry provider with stock diff drive in open-loop mode is another fallback and would change odometry ownership. [Stock limited velocity output](https://control.ros.org/lyrical/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html#publishers)

## Key Decisions & Staging for Next Steps

1. Verify native chaining, sensor validity, shared simulation time, applied effort, and startup and shutdown in Gazebo before tuning. Check that the normal workspace build discovers and loads the plugin.
2. Derive the sampled model and gains. Define the startup and cutoff states, longitudinal and yaw tracking, and the allocation of limited torque.
3. Set measurable pass criteria for standing drift, peak tilt and recovery time after a repeatable perturbation, straight and yaw tracking error, stop time after command expiry, and fault-to-zero latency. Include a disturbance during saturated tracking and measure recovery after the torque limit releases. Record IMU, references, encoder odometry, commanded and applied torques, and update timing in simulation time.

All seven independent Goldfish lenses completed the concept review. The mock test verified the interface handoff, encoder feedback path, and timeout on installed Lyrical packages. The Rusty plugin, Gazebo integration, balance gains, and fault behavior still need implementation and simulation validation.
