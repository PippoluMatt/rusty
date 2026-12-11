---
name: xacro-refactor
description: Refactor ROS 2 *_description packages for visualization. Organize URDF and Xacro modules in assemblies/ with one file per sensor, create an RViz2 XML launch file, update CMake and package.xml, and remove ros2_control and the legacy display launcher.
---

# xacro refactor

Follow all six steps in order in the selected description package. If a step is already complete, verify it and continue. Removing `ros2_control` is the only permitted functional change to the robot model. Preserve the rest of the expanded URDF, including element order. Keep all XML comments free of colons.

## 1. Refactor URDF and Xacro

### Find the model and save the original

1. From the workspace root, look in `src/{project_name}_description/urdf/`. If the project is unspecified, inspect `src/*_description/urdf/`. Identify the entry point from launch files, includes, and macro calls. If several robots still match, ask which one to refactor.
2. Identify the standalone URDF and the Xacro entry point separately from included modules. Their expanded element order may differ. Inventory each sensor instance, including conditional ones. Look for sensor tags, plugins, dedicated links, meshes and mounting joints. Rusty's IMU and lidar both count even without explicit `<sensor>` tags.
3. For Xacro, run `xacro --deps "$entry"` to verify that local includes resolve to the source files under review. If `$(find ...)` cannot find the package or resolves to a stale copy in `install/`, configure the ROS environment to use the source files. Use a temporary ament prefix if needed. Repeat this check after editing.
4. **Before editing any files**, save the original default expansion with `xacro "$entry" -o "$tmp/before.urdf"` and copy the standalone URDF to `$tmp/before-flat.urdf`. If only one entry point exists, use its saved URDF for both baselines. Save separate expansions for the other argument sets needed to cover affected conditional branches.

### Clean up the description

- Delete every `<ros2_control>` element and its descendants, including those in macros, inactive branches, and other URDF copies of the robot. Remove plugins, includes, calls, definitions, and comments used exclusively by ros2_control. Preserve all unrelated content in shared files. Leave no commented-out control code or orphaned control modules.
- Keep the robot's kinematic joints, even when their names also appear in a removed block. Preserve independent transmissions, sensors, plugins, meshes, and other robots. Limit package changes to the files specified below.
- **Never use a colon (`:`) in any XML comment** in the files being refactored, including multiline comments. Rewrite existing comments that contain colons or remove unnecessary comments. Preserve required colons in `xmlns:xacro`, tags, URIs, and expressions. Avoid global replacements.
- Make indentation and spacing consistent. Never round, recalculate, rename, or correct robot data. Preserve link and joint names, order, and poses, along with parent-child relationships, axes, limits, masses, inertia tensors, geometry, collisions, materials, and sensor parameters.

### Keep two entry points and move all includes into `assemblies/`

Keep exactly two model files for the selected robot directly in `urdf/`. Use the robot name from the expanded model. Rusty's layout is shown below.

```text
urdf/
├── rusty.urdf
├── rusty.urdf.xacro
└── assemblies/
    ├── base.urdf
    ├── materials.urdf
    ├── wheels.urdf
    ├── imu_sensor.urdf
    └── lidar_sensor.urdf
```

- `{robot_name}.urdf` is a complete standalone URDF with no Xacro instructions or includes. Preserve its own original order. If missing, generate it from the verified default Xacro expansion.
- `{robot_name}.urdf.xacro` is the modular entry point. Keep the robot name, namespace, public arguments, includes and assembly calls here. If missing, derive it from the saved standalone URDF.
- Move every local include into `urdf/assemblies/`, including existing modules for materials, inertia, the chassis and repeated parts. Use descriptive `.urdf` filenames. Move or rename existing files without leaving duplicate copies. Keep external package references intact.
- Wrap modules in `<robot xmlns:xacro="http://www.ros.org/wiki/xacro">`. Update every caller after a move. From the entry point use `<xacro:include filename="assemblies/wheels.urdf"/>`. From another file in `assemblies/` use `<xacro:include filename="wheels.urdf"/>`. Preserve dependency order, macro scope and resource paths.

### Create one module per sensor instance

- Give every sensor its own `assemblies/{sensor_id}_sensor.urdf`. Use stable instance names such as `front_lidar_sensor.urdf` and `rear_lidar_sensor.urdf` for two lidars. Never combine sensors in a single file or leave a sensor embedded in the chassis module. Shared helper macros may be reused across instance files.
- Put each sensor's existing links, mounting joints, frames, geometry, inertial data and dedicated plugin or sensor elements in its file. Keep shared parent links in their own module. Do not invent missing sensor data or duplicate shared elements.
- Define separate macros in the same file when a sensor's link, joint or plugin originally appeared at different positions. Call them at those positions so the expanded sequence stays identical. Preserve prefixes, conditions and arguments.
- Apply the same ordering rule to repeated structures such as wheels or legs. Parameterize their differences explicitly, including signs, inertias and meshes. Never assume symmetry. If you extract inertial data, call its macro at the original location inside each link.

Before step 2, check both entry points and match the sensor inventory to distinct files. Trace direct and nested includes with `xacro --deps` for the relevant variants. Ensure each sensor module is used, all local includes resolve inside `assemblies/`, and no stale paths or duplicate definitions remain.

## 2. Create the RViz2 XML launch file

Always create or update `src/{project_name}_description/launch/display_{robot_name}.launch.xml`. Use the expanded `<robot name="…">` for `{robot_name}` and the package name from `package.xml` for `{package_name}`. For example, Rusty requires `launch/display_rusty.launch.xml`. An existing Python launch file or a generic `display_rviz.launch.xml` does not satisfy this requirement.

Follow Edgerunner's `display_rviz.launch.xml` structure. Define paths with `<let>` before the nodes and read them with `$(var ...)`. Replace `{package_name}` and `{entry_file}` with the actual package name and the Xacro entry point relative to `urdf/`. Use the package's existing RViz configuration path.

```xml
<launch>
  <let name="urdf_path"
    value="$(find-pkg-share {package_name})/urdf/{entry_file}" />
  <let name="rviz_config_path"
    value="$(find-pkg-share {package_name})/rviz/display.rviz" />

  <node pkg="robot_state_publisher" exec="robot_state_publisher" name="robot_state_publisher">
    <param name="robot_description" value="$(command 'xacro $(var urdf_path)')" />
  </node>

  <node pkg="joint_state_publisher_gui" exec="joint_state_publisher_gui" />

  <node pkg="rviz2" exec="rviz2" output="screen"
        args="-d $(var rviz_config_path)" />
</launch>
```

- Pass the expanded Xacro to `robot_state_publisher` as `robot_description`. For standalone visualization of movable joints, use `joint_state_publisher_gui` as shown. Omit that node for fixed-only models or when another source already provides `/joint_states`. Never launch `controller_manager`, `ros2_control`, or controller spawners, even indirectly.
- If no RViz configuration exists, keep `urdf_path` and replace only `rviz_config_path` with a `<let>` named `fixed_frame` set to the model's root link. Use `args="--fixed-frame $(var fixed_frame)"` for RViz2 and report that it will use its default configuration.
- Check the RViz fixed frame and RobotModel topic. Verify that the XML parses and points to the intended entry point before removing the legacy launcher.

## 3. Rewrite `CMakeLists.txt`

Replace the package's `CMakeLists.txt` with this template. For packages other than Rusty, replace only `rusty_description` in `project(...)` with the exact `<name>` from `package.xml`. Keep `${PROJECT_NAME}` literal.

```cmake
cmake_minimum_required(VERSION 3.20)
project(rusty_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

# Install package data
install(DIRECTORY urdf meshes launch rviz config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
```

Ensure all five directories exist for installation, including `config/` after step 4. If deleting its last file would drop the directory from version control, preserve it with an empty `.gitkeep`.

## 4. Remove the controller configuration

Delete `config/ros2_controller.yaml` if present. Also check the plural filename `config/ros2_controllers.yaml` used by Rusty and remove it when it contains the generated ros2_control configuration. Keep `config/joint_state.yaml` and other unrelated files. Do not delete the whole directory or use a wildcard.

## 5. Update `package.xml`

- Remove dependency declarations whose trimmed value is exactly `controller_manager`, `ros2_control`, `ros2_controllers`, `joints_state_broadcaster`, `joint_state_broadcaster`, `forward_command_controller`, or `mock_components`. Check all dependency tags, including `depend` and `exec_depend`. Both broadcaster spellings must be handled.
- Keep the `ament_cmake` build tool dependency. Ensure runtime dependencies cover the XML launch and its actual nodes, including `xacro`, `robot_state_publisher`, and `rviz2`. Add `<exec_depend>joint_state_publisher_gui</exec_depend>` when the launch uses the GUI and no existing dependency covers it. Add missing runtime dependencies only once. Preserve unrelated dependencies, metadata, and exports.

## 6. Remove the legacy Python launch file

After confirming the replacement `launch/display_{robot_name}.launch.xml` exists and parses, delete only `launch/display.launch.py` if present. Preserve all other launch files. A missing legacy file is already clean.

## Validate the completed workflow

Expand the model again with the same arguments and environment. Run [scripts/verify_urdf.py](scripts/verify_urdf.py) from the workspace root against each entry point's own baseline. Repeat the Xacro comparison for each tested variant. Pass the entire `urdf/` directory for a single robot, or list only the selected robot's sources, including inactive modules. Include the launch and manifest explicitly to check their XML comments.

```bash
entry="$urdf_dir/$robot_name.urdf.xacro"
flat="$urdf_dir/$robot_name.urdf"
xacro "$entry" -o "$tmp/after.urdf"
launch_file="$(dirname "$urdf_dir")/launch/display_${robot_name}.launch.xml"
python3 .agents/skills/xacro-refactor/scripts/verify_urdf.py "$tmp/before.urdf" "$tmp/after.urdf" "$urdf_dir" "$launch_file" "$(dirname "$urdf_dir")/package.xml"
python3 .agents/skills/xacro-refactor/scripts/verify_urdf.py "$tmp/before-flat.urdf" "$flat" "$urdf_dir/assemblies"
check_urdf "$tmp/after.urdf"
check_urdf "$flat"
```

The comparison ignores comments, indentation, and attribute order. It removes control blocks and recognized standard control plugins from the baseline only. Run `check_urdf` when available. Review the source diff for includes, macros, custom plugins, and untested conditions. If the verifier does not recognize a custom control plugin, confirm its purpose and compare against a copy of the baseline with only that plugin removed. Keep the original and report the exception.

Check the manifest against the launch nodes and verify the targeted files and dependencies are gone. Use a fresh build and install directory to avoid stale files. When ROS 2 is available, run the following from the workspace root in a shell with the ROS environment loaded.

```bash
colcon --log-base "$tmp/log" build --packages-select "$package_name" --build-base "$tmp/build" --install-base "$tmp/install"
source "$tmp/install/setup.bash"
ros2 launch "$package_name" "display_${robot_name}.launch.xml" --show-args
```

Check the installed package share for the five directories, both entry points, the complete `urdf/assemblies/` tree, the XML launcher, and any referenced RViz configuration. Confirm the installed Xacro expands to the verified model. The launch check tests discovery and parsing without opening the GUI.

Resolve unexpected differences before delivery. If no reliable baseline is available, work on a temporary copy and explain what prevents verification before replacing the source files. Report both entry points, the file for each sensor, other modules, launch command, package changes, deleted files, checks performed, and any unverified variants.
