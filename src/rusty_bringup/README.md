# Gazebo LQR balance trial

The launch uses one Gazebo server and one `gz_ros2_control` controller manager. The Rusty
balancer claims both wheel efforts. Stock diff drive consumes the balancer's measured wheel
velocities and publishes encoder odometry and `odom` → `base_link`. Use Gazebo pose and the
IMU trace to measure physical pitch.

## Build and inspect the model

```bash
source /opt/ros/lyrical/setup.bash
rosdep install --from-paths src/rusty_description src/rusty_controllers src/rusty_bringup --ignore-src -r -y
colcon build --packages-select rusty_description rusty_controllers rusty_bringup \
  --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select rusty_controllers
colcon test-result --verbose

bringup=$(ros2 pkg prefix --share rusty_bringup)
description=$(ros2 pkg prefix --share rusty_description)
xacro "$description/urdf/rusty.urdf.xacro" -o /tmp/rusty_display.urdf
xacro "$description/urdf/rusty.urdf.xacro" gazebo_control:=true \
  controllers_file:="$bringup/config/rusty_controllers.yaml" -o /tmp/rusty_balance.urdf
gz sdf -p /tmp/rusty_balance.urdf > /tmp/rusty_balance.sdf
```

The trial requires the test-only Gazebo probe installed by `BUILD_TESTING=ON`. The default
Xacro remains available for RViz display. The Gazebo profile uses 0.05 m spherical contact
shapes on a 0.234 m track. Each wheel has one ground contact, as in the reduced model.
The visual wheel meshes and CAD inertias are retained. Its IMU remains on `imu_link` and reports world-referenced
orientation. Wheel references remain limited to 80 rad/s (4 m/s at 0.05 m radius). The physics
joint limit in the Gazebo profile is 200 rad/s to leave room for corrective wheel motion. Spawn
pitch defaults to the model's upright equilibrium.

## Paused feedback and calibration

The launch uses the shell's ROS domain and discovery settings. A shell with no `ROS_DOMAIN_ID`
uses domain 0. For concurrent runs, use a unique `ros_domain_id` and `gz_partition` per launch
and use those same settings in the terminals attached to each run. To inspect the current ROS
graph while bypassing a stale CLI daemon, run `ros2 topic list --no-daemon`.

```bash
ros2 launch rusty_bringup rusty_gazebo.launch.xml phase:=feedback gui:=false rviz:=false \
  measurements:=/tmp/rusty_timing.json
```

The launch opens both the Gazebo client and the `odom` RViz profile by default. Use `gui:=false`
and `rviz:=false` for a headless run. The coordinator advances the paused world one 1 ms step at a time until the group
is active, fresh wheel position, velocity and wrench are observed, and three fresh upright
IMU samples qualify. The world targets a real-time factor of 0.75. The physics step and 500 Hz
control rate are unchanged in simulation time. The startup deadline is 30 s at wall time and each step has 1 s to
advance `/clock`. `phase:=feedback` leaves the world paused and inhibits both wheel outputs.
With `measurements` set, it steps through a private, bounded reference stimulus with the
wheel outputs inhibited and saves the observed update period, feedback age and reference delay.

After the capture, use the orderly shutdown service before starting a different run.

```bash
ros2 service call /rusty_balance_startup/shutdown std_srvs/srv/Trigger '{}'
ros2 run rusty_controllers derive_lqr_gains.py /tmp/rusty_balance.urdf \
  "$bringup/worlds/rusty_balance.sdf" --controllers "$bringup/config/rusty_controllers.yaml" \
  --input-weight-scale 400 --measurements /tmp/rusty_timing.json --report /tmp/rusty_calibration.json
ros2 launch rusty_bringup rusty_gazebo.launch.xml phase:=balance calibration:=/tmp/rusty_calibration.json
```

The report binds the measurements and sampled-model result to the expanded robot, world
and controller YAML. Regenerate the YAML block with `--write` against the source YAML when
changing the plant. Use `controllers_file:=` to launch a separate calibration YAML. The
initial DARE weight is the inverse squared total effort cap. The installed Gazebo calibration
uses 400 times that weight with the 25° cap seed and keeps the validated per-wheel effort caps. The sphere contact
profile removes the stationary turn resistance of the earlier full-width cylinder collision. Omitting the weight
scale reproduces the initial design seed. Rebuild and capture fresh timing after a model, configuration, simulator
or controller-manager change. The sampled check tests the combined PI/LQR about the stationary
equilibria with encoder and IMU delay. It also checks the acceleration-limited command ramps
and their stop with the measured reference delay, saturation and anti-windup. Both sampled
checks must pass before motion admission. The Gazebo trials measure the response with contact
and external disturbances.

`phase:=balance` enables capped balance with command admission closed. After passing `standing`,
`disturbance` and `tilt_cutoff`, `phase:=trial` opens a session-specific test publisher input.
Use it for controlled movement and timeout trials. Record each result in the calibration JSON
under `gazebo_trials`, keyed by the names below. Give each entry a boolean `passed` and an
`evidence` reference to its bag and measurements, for example
`"standing": {"passed": true, "evidence": "balance_run/standing_report.json"}`.
A recorded failure blocks torque-enabled phases until a fresh run and calibration are evaluated.
A latched controller fault during a motion trial closes admission and prevents rearming that
run. `phase:=drive` requires passing evidence for every listed trial.

## Inspect and record

```bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic info /clock --verbose
ros2 topic echo --once /rusty/imu
ros2 topic echo --once --qos-durability transient_local /rusty_balance_startup/status
ros2 topic echo --once /rusty_lqr/diagnostics
ros2 topic echo --once /rusty/test/effort_trace
ros2 bag record -o rusty_balance_run --topics /clock /rusty/imu /joint_states \
  /diff_drive_controller/odom /diff_drive_controller/cmd_vel_out /tf /tf_static \
  /rusty_lqr/diagnostics /rusty/test/effort_trace /rusty_balance_startup/status
```

Inspect sensor and effort topics while physics is stepping or running. Record the resolved
input and relay topic as well for command trials. The trace samples
commands after the control write and before physics. Use the trace header time to align it
with the balance diagnostics. Require `force_present=1` and `force_nm=0` for both wheels to
acknowledge a zero write, with no `velocity_command_present`. After release, an absent force
component is allowed. Wheel odometry is invalid during a wheel feedback fault and gets a new
origin on rearm. The probe's simulator-side interlock clears both effort commands on an
in-process time reset and stays latched until restart. A failed activation or forced release
requests a separate zero at the next simulator write boundary.

| Evidence key | Measurement in simulation time |
| --- | --- |
| `timing` | Period p99 ≤ 2.5 ms, IMU age ≤ 10 ms, measured encoder and reference delays, and accepted sampled model. Check exactly one `/clock` publisher, both effort claims and encoder odometry. Compare IMU and world pitch after URDF-to-SDF conversion. |
| `standing` | Ten seconds within 2° pitch and 0.05 m horizontal drift on flat ground. |
| `disturbance` | Use `/world/rusty_balance/wrench` to apply a repeatable pitch impulse chosen to produce about 5° of excursion. Record the wrench and pose, peak and drift. Require return to ≤ 2° within 2 s. Repeat during movement and saturation. |
| `straight`, `turning` | Measure both directions at 4 m/s and 20 rad/s. Require settled absolute errors ≤ 0.005 m/s and ≤ 0.03 rad/s, cutoff preserved and wheel efforts inside their caps. |
| `timeout` | Stop publishing without a final zero. Check the stock limiter after 0.5 s, and measure ≤ 0.005 m/s and ≤ 0.03 rad/s within another 2 s with balance active. |
| `tilt_cutoff`, `sensor_cutoff` | Push past 35°, or interrupt/reject required feedback. Measure ≤ 3 ms from fault detection to an explicit two-wheel zero at physics and verify the latch. |
| `orderly_release`, `forced_release`, `failed_activation` | Observe explicit two-wheel zero before orderly release, then observe post-release force and fallback velocity. Test forced release starting with nonzero effort and failed activation separately. |
| `freshness` | During rearm, inject delayed old-session, zero-stamped, pre-rearm and future commands. Only a fresh command on the new input may reach diff drive. |
| `rewind` | Test an unexpected Gazebo rewind during a nonzero effort request. Verify the interlock clears both wheels at physics and requires restart. |

For a repeatable disturbance, send a torque about the lateral axis using Gazebo Transport.
Calibrate the magnitude and record the actual value for repeated trials.

```bash
GZ_PARTITION=${GZ_PARTITION:-rusty_balance_trial} gz topic -t /world/rusty_balance/wrench -m gz.msgs.EntityWrench -p \
  'entity: {name: "rusty::base_link", type: LINK}, wrench: {torque: {y: 1.0}}'
```

To test the two paused-start faults, run feedback separately with `spawn_pitch:=0.2` and
with `imu_topic:=/rusty/test/disabled_imu`. Check that the session never opens command
admission and that the launch exits within the wall-time limit.

## Keyboard, disarm and upright reset

```bash
ros2 launch rusty_bringup rusty_gazebo.launch.xml
```

The launch defaults to `phase:=drive` and uses the installed acceptance record. The report
applies to the tested model, controller configuration, world and ROS backend versions. Use
`calibration:=<path>` for a changed setup with a new report. [Installed acceptance record](config/gazebo_acceptance.json)

Run the keyboard helper in a second terminal with the workspace sourced.

```bash
ros2 run rusty_bringup gazebo_teleop.py
```

The helper waits for `ready` and starts `teleop_twist_keyboard` with the session topic and
simulation timestamps. It starts at 3.0 m/s and 15.0 rad/s. Hold a movement key for sustained
motion. Use `w`/`x` to adjust linear speed and `e`/`c` to adjust turning speed. Diff drive caps
requests at 4 m/s and 20 rad/s. The balancer scales combined requests to keep both wheel
references within 80 rad/s (4 m/s at 0.05 m radius). A keypress sends one command, and diff
drive begins braking after 0.5 s of simulation time without a fresh command.

The coordinator logs publisher discovery and reasons for rejecting stale or invalid stamped
commands. During motion, the diagnostics report `left_reference` and `right_reference`.
Use the `input` from the status message to publish at 4 m/s for 5 s of wall time.

```bash
RUSTY_INPUT=$(ros2 topic echo --once --qos-durability transient_local --field data \
  /rusty_balance_startup/status | head -1 | python3 -c 'import json,sys; print(json.load(sys.stdin)["input"])')
ros2 topic pub -s -r 10 -t 50 "$RUSTY_INPUT" geometry_msgs/msg/TwistStamped \
  '{header: {stamp: now}, twist: {linear: {x: 4.0}}}'
```

The `header.stamp: now` field is required: `-s` only makes the CLI node read the simulation
clock, it does not stamp the header, and an unstamped command is rejected.

Disarm from a separate terminal; the keyboard keeps ownership of its own terminal:

```bash
ros2 service call /rusty_balance_startup/disarm std_srvs/srv/Trigger '{}'
```

Wait for `disarmed` before repositioning Rusty upright in Gazebo. Set the pose using the
Gazebo GUI or `/world/rusty_balance/set_pose`. At model equilibrium, place `base_link`
approximately 0.11544 m above the flat floor at pitch −0.01665 rad and roll 0. Wait for the
world to be paused and the robot to be stationary before requesting rearm.

```bash
ros2 service call /rusty_balance_startup/rearm std_srvs/srv/Trigger '{}'
```

Restart the keyboard helper after rearming to connect to the new session. The coordinator unloads
stock diff drive after zero effort is observed, then gives the reloaded controller a fresh
private command topic and odometry origin. Command stamps must be strictly after rearm,
no later than the current simulation clock, and younger than 0.5 s. For an orderly run exit,
call `/rusty_balance_startup/shutdown`. For a requested world time reset, shut down the run,
restart Gazebo and the controller manager, and establish a new session.

## Local verification results

Tested with Gazebo Sim 10.7.0, `gz_ros2_control` 3.0.9, controller manager 6.14.0
and diff drive 6.11.0. The expanded model revision and nominal poles are recorded in
[the controller YAML](config/rusty_controllers.yaml). All times in the table are simulation
time except the startup deadline.

| Check | Observation |
| --- | --- |
| Build and load | Three ROS packages built. Five C++ controller tests passed. Both Xacro profiles expanded; the Gazebo SDF retained `imu_link`, the fixed mount and both wheel contact shapes. The installed controller loaded and switched as a group. |
| Chain timing | The balancer ran before diff drive. The period p99 was 2 ms over 80 observed updates. The pre-physics encoder observation was 1 ms old. Wheel references arrived one control update later, with 1 ms maximum ROS clock delivery lag. The maximum IMU age during the paused capture was 2 ms. The acceptance record includes the largest IMU age observed during the running trials and the sampled model result for that age. |
| Upright | Over 10 s, peak measured pitch was 0.954°, wheel encoders showed no drift, and the measured real-time factor was 0.75. |
| Startup faults | The tilted spawn stopped with `start_pose` and zero wheel effort. In the initial trial, missing IMU stopped at the 30 s wall-time deadline with admission closed. |
| Disturbance and saturation | A 0.0125 N·m·s impulse at rest produced a 3.22° peak with saturation. Pitch recovered to ±2° in 0.284 s after the peak. The acceptance record includes the impulse and recovery measurements during forward motion. |
| Tilt and sensor cutoff | The probe observed both wheel commands at explicit zero 1 ms after a tilt trip or IMU expiry. IMU expiry was detected at 12 ms sample age on the 2 ms control grid. |
| Release and rewind | Orderly shutdown observed zero before release. Forced release from nonzero effort produced explicit zero at the physics boundary. An in-process rewind closed the session and recorded both efforts at zero with the interlock latched during reset. With simulated hardware inactive in the initial trial, group activation failed and the probe recorded zero wheel effort. |
| Rearm and command freshness | Rearm removed the prior diff-drive subscriber. Zero-stamped, pre-rearm, future and prior-session messages kept the wheel references at zero. A valid 0.04 m/s command on the previous 0.04 m/s configuration reached 0.8 rad/s wheel references. |
| Straight, turning and combined motion | At the previous 0.04 m/s and 0.20 rad/s limits, both directions tracked within 0.005 m/s and 0.03 rad/s. The combined command reached the 1 rad/s wheel reference cap. |
| Timeout | By 2.35 s after the last command, wheel references were zero, linear speed was within 0.005 m/s of rest, and yaw rate was within 0.03 rad/s, with balance active. |
| Initial gain seed | In the original trial, the sampled model and Gazebo reached the tilt cutoff during the acceleration-limited 0.02 m/s command. The calibrated DARE weight kept the same effort cap and removed the saturation in the sampled command ramps. |
| Keyboard | At the previous 0.04 m/s limit, the default launch started Gazebo and RViz with no domain override. The keyboard helper connected on the same ROS graph. The `w` key increased measured straight speed from 0.030 to 0.040 m/s, and the encoders recorded 0.104 m of forward travel over a 3 s input. The 4 m/s / 20 rad/s caps require fresh Gazebo acceptance trials. |
