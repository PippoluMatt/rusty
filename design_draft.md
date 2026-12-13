# Rusty LQR balancing controller

- **Author** PippoluMatt
- **Status** Draft
- **Date** 2026-12-12

## Overview

Rusty is a two-wheeled self-balancing robot. This design adds a C++ controller to ROS 2 Lyrical that keeps Rusty upright while standing, driving, and turning. The standard `diff_drive_controller` accepts `TwistStamped` commands, publishes encoder-based odometry, and passes wheel speed references to the new controller. The new controller uses PI and dynamic feedforward to track movement, and LQR with IMU and encoder feedback to stabilize the robot through wheel torque.

The first trial runs in Gazebo with `ros2_control`. The operator drives with `teleop_twist_keyboard` and uses RViz2 to inspect odometry and transforms. The same command interface will support future Nav2 integration. [Approved concept brief](concepts_brief.md)

## The Problem

Rusty needs active control to remain upright, even when the requested speed is zero. Accelerating and turning also use the wheel torque needed to recover from a tilt. The controller must keep enough torque available for balance while following a movement command. The first Gazebo trial must show how the robot responds both when movement commands expire and when tilt exceeds the cutoff threshold.

## Goals

- Run the stock diff-drive controller and the balancing controller together in Gazebo. Verify that stamped forward and turn commands produce wheel speed references, that applied wheel torques respond, and that odometry follows encoder measurements.
- Hold a stationary balance and recover from a repeatable disturbance. Record peak pitch, recovery time, and drift. During straight driving and turning, record speed tracking and verify that balance takes priority when torque is limited.
- Let a nonzero keyboard command expire. Measure the stop time and confirm that the robot remains upright with balance active.
- Exceed the configured tilt limit in a controlled trial. Measure the time until both applied wheel torques reach zero. Verify the proposed deliberate rearm from an upright state and require a fresh command before resuming movement.

The [verification plan](#verification-plan) sets initial simulation tolerances for drift, pitch, speed error, recovery, stopping, and torque cutoff. [Approved test scope](concepts_brief.md#goals-vs-non-goals)

## Non-Goals

- Nav2 bringup and autonomous navigation.
- Deployment and tuning on the physical robot.

## Technical Plan (Architecture)

### Controller chain

```mermaid
flowchart LR
    keyboard["teleop_twist_keyboard"] -->|"cmd_vel · TwistStamped"| drive["Stock diff_drive_controller"]
    drive -->|"Two wheel speed references"| balance["Rusty balancing controller"]
    balance -->|"Measured wheel velocity states"| drive
    balance -->|"Left and right effort"| gz["Gazebo · ros2_control hardware"]
    gz -->|"Wheel positions and velocities"| balance
    imu["Gazebo IMU"] -->|"Gazebo IMU message"| bridge["ros_gz_bridge"]
    bridge -->|"Stamped sensor_msgs/msg/Imu"| balance
    drive -->|"Planar odometry and TF"| rviz["RViz2"]
```

Convert the `rusty_controllers` scaffold under `src/` into a loadable `ChainableControllerInterface` plugin. The normal `colcon` workspace discovery already finds the package. Keep the stock diff-drive controller subscribed to stamped commands. Its wheel names use the balancer's exported prefixes, such as `rusty_lqr/left_wheel_joint`. Each prefix exposes a velocity command for the requested wheel speed and a separate velocity state for measured feedback. Set `open_loop=false` and `position_feedback=false` to match the verified mock configuration. The balancer claims the two physical `effort` interfaces and reads the physical wheel states. Populate the exported feedback from valid readings before diff drive uses it. [Controller scaffold](src/rusty_controllers/include/rusty_controllers/rusty_lqr_controller.hpp) · [Lyrical controller chaining](https://control.ros.org/lyrical/doc/ros2_control/controller_manager/doc/controller_chaining.html) · [Diff-drive interface lookup in 6.11.0](https://raw.githubusercontent.com/ros-controls/ros2_controllers/6.11.0/diff_drive_controller/src/diff_drive_controller.cpp#L68-L95)

The mock integration ran the downstream controller before diff drive and showed that the next control update can consume the new velocity reference. Record the update order, wheel feedback age, and reference delay in Gazebo. Include the observed delay when checking the stability of the full sampled loop. Diff drive owns planar odometry and its TF. Use Gazebo pose and the IMU to evaluate actual pitch and to check how chassis tilt affects wheel-derived motion. [Mock observations](concepts_brief.md#controller-chain-and-encoder-feedback) · [Stock planar odometry](https://raw.githubusercontent.com/ros-controls/ros2_controllers/6.11.0/diff_drive_controller/src/diff_drive_controller.cpp#L260-L287)

### Balance and motion control

1. **Estimate the state.** Resolve pitch relative to gravity and the angular velocity about the lateral axis in `base_link`. Use wheel position and velocity for longitudinal state and wheel speed difference for turning. Validate the sign and the correction for chassis pitch when converting relative wheel motion to travel at the axle. Work in metres, seconds, radians, and newton-metres. [Wheel axes and IMU mount](src/rusty_description/urdf/rusty.urdf.xacro) · [Repository conventions](AGENTS.md)
2. **Generate a motion reference.** Recover forward speed and yaw rate from the wheel references using the same wheel geometry as diff drive. Apply the longitudinal PI to measured speed error and combine its result with the acceleration implied by the limited command. Use the same robot model to derive a bounded lean reference and its feedforward torque. Form the yaw demand from the yaw-rate tracking error and the acceleration reference. Save the model, gains, and sample period together so the combined PI and LQR can be checked whenever the plant or timing changes.
3. **Allocate the torques.** Use the discrete LQR around an upright, zero-speed target as the common stabilizing contribution. Fit the change in LQR demand caused by the moving reference, longitudinal feedforward, and differential yaw torque into the remaining per-wheel effort limits. Feed the difference between requested and allocated motion back to the integrators so they stop accumulating an unattainable request. Check the combined controller at rest, during travel, and when leaving saturation after a disturbance.

### IMU input

The first trial uses a stamped ROS topic. Configure `ros_gz_bridge` to forward the Gazebo IMU as `sensor_msgs/msg/Imu` with its original acquisition timestamp in simulation time. Keep `gz_ros2_control` as the hardware path for wheel state and torque. [Bridge conversion](https://github.com/gazebosim/ros_gz/blob/ros2/ros_gz_bridge/src/convert/sensor_msgs.cpp) · [Stock Gazebo IMU forwarding](https://raw.githubusercontent.com/ros-controls/gz_ros2_control/lyrical/gz_ros2_control/src/gz_system.cpp#L136-L186)

The controller's subscription validates frame, orientation, angular velocity, and stamp outside the real-time update. Transfer the latest complete sample as a fixed-size snapshot through a nonblocking handoff. The update can reuse the previous valid sample until it reaches its age limit. Validate the gravity reference and axes against a known Gazebo pose and measure acquisition-to-update age and gaps under load. Accept the gains only after the combined command and sensor delays pass the stability and fault-response checks. [Gazebo IMU orientation reference](https://github.com/gazebosim/gz-sim/blob/gz-sim10/src/systems/imu/Imu.cc#L206-L236)

### Bringup and fault handling

Extend the existing Gazebo launch, Xacro, and controller YAML together. Add the simulator's `ros2_control` hardware and IMU system, use one Gazebo simulation clock, and activate the balancer and diff drive as a group. Provide `joint_state_broadcaster` data to the existing robot state publisher and RViz2. The launch must establish a repeatable upright start and the controller must wait for valid feedback before producing effort. Keep teleoperation in the terminal and document the resolved command topic with stamped commands and simulation time. [Gazebo launch](src/rusty_bringup/launch/rusty_gazebo.launch.xml) · [Control Xacro](src/rusty_description/urdf/rusty.ros2_control.xacro) · [Controller YAML](src/rusty_bringup/config/rusty_controllers.yaml)

A missing fresh movement command is handled by diff drive's timeout. The balancer follows the resulting zero movement target with balance active. Excess tilt, a lost or invalid IMU sample, or a discontinuity that invalidates the control period disables both torque commands. Keep fault inhibition active until a deliberate upright reset of the controller chain. Clear motion references and integrators during rearm. Verify on the installed stock controller that the lifecycle transition clears its command buffer and a previous nonzero command has no effect after rearm. Observe the actual Gazebo effort through cutoff and deactivation, including while effort interfaces are released. [Diff-drive activation, deactivation, and buffer reset](https://raw.githubusercontent.com/ros-controls/ros2_controllers/6.11.0/diff_drive_controller/src/diff_drive_controller.cpp#L500-L615)

### Timing and diagnostics

Measure the effective control period against the configured 500 Hz target and record IMU age, reference delay, saturation, and fault-to-zero time in simulation time. Resolve interface handles, frame transforms, parameters, and buffers before running the balance loop. The cycle uses fixed-size inputs and outputs, with no blocking calls or dynamic allocation in the new controller update. Publish operating-state changes and sampled diagnostics outside that update.

## Alternatives Considered

| Alternative | Benefit and cost | Decision |
| --- | --- | --- |
| Independent PI controller per wheel | Standard PI controllers can track each wheel speed, with individual gains and limits. They do not share pitch feedback or reserve stabilizing torque across both wheels. | Rejected for Rusty. One controller needs to use the IMU and allocate both wheel torques together. |
| Recompute wheel references from `cmd_vel_out` | Keeps the stock body-speed limits and offers a stamped ROS topic for the handoff. The downstream controller must calculate wheel speeds again and receive another asynchronous message. | Rejected for the first trial. Native chaining delivered wheel references and encoder feedback in the local mock test. |
| Carry wheel references through a Gazebo hardware adapter | The adapter can stage wheel references explicitly and keep the standard diff-drive kinematics. It adds simulator-specific interface code and a read-cycle handoff whose timing must still be measured. | Deferred. Revisit if the native chain's measured scheduling makes it unsuitable in Gazebo. |
| Run stock diff drive open loop and publish measured odometry separately | Removes the return-state dependency from the controller chain. It transfers encoder odometry and TF ownership to another component, which must be the sole source of canonical odometry. | Deferred. Revisit only if the stock controller cannot use the encoder-state aliases reliably in Gazebo. |
| Deliver stamped IMU values through a custom hardware adapter | A single read can expose orientation, angular velocity, and acquisition time through `ros2_control` state handles. The simulator-specific adapter needs its own build and validation, including a coherent handoff from the Gazebo sensor. | The author selected the stamped ROS topic for the first trial. Revisit the adapter if the topic cannot preserve simulation timestamps or meet the measured sensor-age budget. |

[Approved concept alternatives](concepts_brief.md#alternatives-weighed) · [Stock limited velocity output](https://control.ros.org/lyrical/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html#publishers) · [Gazebo hardware adapter API](https://control.ros.org/lyrical/doc/gz_ros2_control/doc/index.html#advanced-custom-gz-ros2-control-simulation-plugins)

## Detailed Implementation Plan

1. **Enable the Gazebo control path.**

   - Modify [rusty.urdf.xacro](src/rusty_description/urdf/rusty.urdf.xacro) to take a Gazebo control flag and a controller YAML path. The default describes the robot for display. The Gazebo launch turns the flag on and passes the installed YAML path.
   - Fix [rusty.ros2_control.xacro](src/rusty_description/urdf/rusty.ros2_control.xacro) and make it a Gazebo-only module. Use the stock `gz_ros2_control/GazeboSimSystem` and the Gazebo controller-manager plugin. Expose `effort` commands and `position` and `velocity` states for each physical wheel. Disable the simulator's fallback joint hold so an unclaimed joint does not get a zero-velocity motor command. Verify effort through the last active write and after interface release.
   - Modify [imu_sensor.urdf](src/rusty_description/urdf/assemblies/imu_sensor.urdf) to configure the Gazebo IMU on `imu_link` when Gazebo control is enabled. Set a nominal 500 Hz sample rate and the Gazebo topic `/rusty/imu`. Configure a world orientation reference and verify the resulting sensor pose and frame after URDF-to-SDF conversion, including a tilted spawn. Preserve the existing fixed mount for robot state publishing.
   - Create `src/rusty_bringup/worlds/rusty_balance.sdf` with a flat floor, 1 ms physics steps, the IMU system, and the world systems for model creation, scene updates, and repeatable test disturbances. The roll and contact checks use the latest robot description and wheel collision geometry. [Gazebo integration](https://control.ros.org/lyrical/doc/gz_ros2_control/doc/index.html) · [Gazebo disturbance system](https://gazebosim.org/api/sim/10/classgz_1_1sim_1_1systems_1_1ApplyLinkWrench.html)

2. **Wire the launch, clocks, and controller parameters.**

   - Modify [rusty_gazebo.launch.xml](src/rusty_bringup/launch/rusty_gazebo.launch.xml) to launch the installed world, spawn Rusty upright at wheel contact height, use simulation time across the ROS nodes, run the bridge and controller spawners, and offer an RViz toggle for headless tests. Use `--activate-as-group` for `rusty_lqr` and `diff_drive_controller`, with finite service and switch timeouts. For a repeatable first start, load the world paused, start the spawners, and advance in bounded physics steps until valid feedback arrives and the controller reports balance active. Then start continuous simulation. Stop advancing if the startup timeout expires or the robot leaves the upright start range. Report the reason and keep torque inhibited.
   - Create `src/rusty_bringup/config/gazebo_bridge.yaml` for one-way Gazebo-to-ROS bridges for `/clock` and `/rusty/imu`. Use a sensor-data queue for the IMU and preserve its source stamp. Use `imu_link` as the ROS frame after verifying the Gazebo sensor mount. The balance subscription keeps at most one sample awaiting processing.
   - Complete [rusty_controllers.yaml](src/rusty_bringup/config/rusty_controllers.yaml) with the 500 Hz manager rate, `joint_state_broadcaster`, `rusty_lqr`, and the standard `diff_drive_controller`. Use wheel aliases `rusty_lqr/left_wheel_joint` and `rusty_lqr/right_wheel_joint`, closed-loop velocity feedback, and `odom` and `base_link` for planar odometry. Validate the nominal 0.05 m radius and 0.234 m track against the spawned model. Configure a 0.5 s command timeout, initial command caps of 0.02 m/s and 0.10 rad/s, and acceleration and deceleration limits of 0.05 m/s² and 0.30 rad/s² in both directions. Combined requests must respect the wheel reference limit of 1 rad/s. Keep validated model parameters, LQR gains, PI gains, and per-wheel torque caps in this YAML.
   - Create `src/rusty_bringup/rviz/balance.rviz` with an `odom` fixed frame and displays for the robot, odometry, and TF. Use Gazebo and the IMU trace for physical pitch. Modify [bringup CMakeLists.txt](src/rusty_bringup/CMakeLists.txt) to install the world and RViz profile. Modify [bringup package.xml](src/rusty_bringup/package.xml) to declare the Gazebo control and bridge packages, spawners, controllers, and keyboard teleop runtime dependencies. [Group activation](https://control.ros.org/lyrical/doc/ros2_control/controller_manager/doc/userdoc.html#spawner) · [Bridge configuration](https://github.com/gazebosim/ros_gz/tree/ros2/ros_gz_bridge)

3. **Implement and export the balance plugin.**

   - Update [rusty_lqr_controller.hpp](src/rusty_controllers/include/rusty_controllers/rusty_lqr_controller.hpp) and add `src/rusty_controllers/src/rusty_lqr_controller.cpp`. Register the plugin as `rusty_controllers/RustyLQRController`. Resolve and validate wheel handles, the IMU mount, gains, and bounds during configuration or activation. Export two velocity command handles and two raw encoder velocity state handles. Seed the exported states from valid hardware handles during activation before diff drive uses them. On invalid wheel feedback, fault the balance controller and report the need to reset the chain. Only the balance plugin writes physical torque.
   - Subscribe to `/rusty/imu` outside the control cycle. Validate the frame, finite fields, quaternion norm, simulation stamp, and time order. Map the orientation and angular velocity from the configured IMU mount to `base_link`. Transfer a fixed-size snapshot through a nonblocking handoff. On contention, retain the previous sample and apply the same age check. Expose mode, fault cause, IMU age, pitch, references, requested and final efforts, and saturation through a bounded diagnostic snapshot read outside the update.
   - Use three operating states. **Waiting** commands zero effort until valid encoder data and three fresh IMU samples confirm an upright start. **Balancing** runs the control law and treats zero speed references, including command timeout, as an active stop. **Faulted** latches zero effort on excessive tilt, stale or invalid required feedback, or a discontinuity in control time. Use 35° relative to gravity for cutoff, 5° and 0.25 rad/s for upright rearm, and 10 ms as the initial IMU age limit in simulation time. While faulted, keep writing both zero efforts through the claimed handles. Reactivate the complete chain only after placing the robot upright and clearing references, scratch state, and PI integrators. Verify that diff drive discards its previous command and requires a fresh command for motion.
   - Create `src/rusty_controllers/rusty_controllers.xml` for plugin registration and modify [controller CMakeLists.txt](src/rusty_controllers/CMakeLists.txt) and [controller package.xml](src/rusty_controllers/package.xml) to build the C++20 library, install its headers and plugin metadata, and declare its direct ROS dependencies. These include the controller and hardware interfaces, pluginlib, lifecycle support, real-time handoff, IMU messages, frame math, and diagnostic messages. Load the plugin through the normal `colcon` overlay.

4. **Derive and implement the sampled control law.**

   - Create `src/rusty_controllers/src/balance_control.hpp` and `src/rusty_controllers/src/balance_control.cpp` for the fixed-size calculation, separate from ROS access. Inputs are signed wheel state, base tilt and pitch rate, limited references, period, and validated gains. Outputs are left and right efforts plus the values needed for diagnostics. Define positive effort around each wheel's `+Y` axis and positive body pitch as forward tilt. For axle travel under the near-upright, no-slip model, add the change in chassis pitch to the mean relative wheel angle before multiplying by radius. Apply the corresponding rate correction for longitudinal speed. Use the difference between right and left relative wheel rates for the encoder yaw estimate. Use gravity-referenced tilt for the cutoff and pitch relative to the model's upright equilibrium for the control law. [Wheel and IMU layout](src/rusty_description/urdf/rusty.urdf.xacro)
   - Create `src/rusty_controllers/scripts/derive_lqr_gains.py` for offline gain derivation. Read masses and transformed inertias from the expanded URDF, combine the rigid chassis, IMU, and lidar into one body, and keep wheel inertia separate. Use the body's equilibrium above the axle as the linearization point. The longitudinal state is axle displacement, pitch error, axle speed, and pitch rate in that order. The longitudinal input is the sum of the two motor torques. For generalized coordinates axle displacement and pitch, include both the axle force `sum torque / wheel radius` and the opposing reaction torque on the chassis. Discretize with zero-order hold at 2 ms and solve the discrete Riccati equation offline. Check controllability, positive input cost, and closed-loop poles. Save the model values, weights, sample period, gains, and derived feedforward coefficients with the Gazebo configuration. SciPy is an offline tuning dependency. [Discrete Riccati solver](https://docs.scipy.org/doc/scipy/reference/generated/scipy.linalg.solve_discrete_are.html)
   - Form a bounded longitudinal acceleration demand from the rate-limited speed command and PI speed error. Use the same linearized equations to solve for feedforward torque and lean at that acceleration with zero pitch acceleration. Form the yaw torque difference from yaw-rate PI feedback and the yaw acceleration feedforward using effective yaw inertia. Use bounded reference changes and a bounded longitudinal reference error. Start the speed and yaw PI bandwidth below one fifth of the inner balance bandwidth, then verify the combined sampled loop with the measured delay.
   - Evaluate the LQR first against upright, zero-speed targets using the bounded displacement reference. Allocate that common stabilizing torque within both wheel caps. Calculate the incremental torque for tracking the moving reference and add its model feedforward. Combine that with the yaw torque difference and scale the two motion contributions by the same factor up to the remaining per-wheel limits. With no saturation this recovers the full moving-reference LQR and feedforward. Apply anti-windup using the achieved versus requested motion contribution in each PI channel. Start simulated torque caps from the model's recoverable envelope and retain only caps validated in Gazebo. Keep the physical joint limits as an upper bound.

5. **Add targeted verification and the operator procedure.**

   - Create `src/rusty_controllers/test/test_balance_control.cpp` and wire it into the controller CMake and test dependencies. Check wheel and pitch signs, symmetric torque direction, differential turn direction, unequal wheel caps, balance priority, integrator recovery after saturation, and zero output on invalid state or a latched cutoff.
   - Create `src/rusty_bringup/test/gazebo_balance_probe.cpp` as a test-only Gazebo probe. Read each `JointForceCmd` between the control write and the physics step, and record it with simulation time and body pose. Use the probe to verify the effort that reaches Gazebo even when the controller is faulted or unclaimed. Build it only with testing enabled in the bringup CMake file, declare the simulator test dependency in the bringup manifest, and enable the probe through an opt-in launch flag passed to the Gazebo Xacro module. Verify the sampling order with a known effort transition before using the trace for acceptance.
   - Modify [README.md](README.md) to link the installed launch and the operator and verification procedure. Add `src/rusty_bringup/README.md` with the build, paused startup, headless run, stamped keyboard command using simulation time, topic and interface inspection, recording, and upright reset procedure. Update [the dependency guide](docs/depend/depend.md) with the direct ROS packages and offline tuning dependencies.

### Verification Plan

First build the three ROS packages with Colcon and verify plugin discovery from the install overlay. Expand the default and Gazebo Xacro profiles and check that the resulting model names and sensor frames match the configuration. In headless Gazebo, confirm exactly one controller manager, active controllers, exclusive claims on both wheel efforts, stamped IMU input, and encoder-based odometry with zero movement reference. Repeat the startup and shutdown with RViz2 enabled. Validate the control loop and the cutoff before running repeated teleoperation trials.

The following are initial Gazebo acceptance targets. Use simulation time for all intervals and record commanded and applied effort, pitch, encoder states, controller mode, and sample age. Report measured results alongside the gains and model version.

| Trial | Pass criterion |
| --- | --- |
| Timing and feedback | At the 500 Hz target, the 99th-percentile update period is at most 2.5 ms during normal operation. IMU samples stay within 10 ms. Record command handoff delay and validate it in the sampled model. Any interval outside the validated control range must inhibit torque. |
| Standing and disturbance | Hold upright for 10 s within 2° pitch and 0.05 m drift on flat ground. Apply a repeatable pitch disturbance calibrated to roughly a 5° excursion, then return within 2° in 2 s. Repeat during commanded movement and effort saturation to check integrator recovery. |
| Straight and turning commands | Track 0.02 m/s straight and 0.10 rad/s in-place yaw in both directions. After settling, keep respective absolute tracking errors within 0.005 m/s and 0.03 rad/s, with pitch below the cutoff and effort within both wheel caps. |
| Command timeout | Send a nonzero stamped command and stop publishing without a final zero message. Confirm that diff drive starts the stop after its 0.5 s timeout and that the robot settles below 0.005 m/s and 0.03 rad/s within 2 s of timeout, with balance still active. |
| Tilt, sensor loss, and rearm | After detection of 35° tilt or expiry of the 10 ms IMU age limit, both Gazebo efforts reach zero by the next 2 ms control period plus one 1 ms physics step under nominal timing. They remain zero despite new commands. Reactivation starts upright with no previous motion demand. Verify zero effort through deactivation and prevent any resumption after a clock reset until rearm. |
