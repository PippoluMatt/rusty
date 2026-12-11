---
name: xacro-to-mujocom
description: Convert ROS URDF or Xacro robot descriptions into MuJoCo MJCF using the Edgerunner workflow. Use for new robot ports, regenerating models after description changes, and checking the resulting model, actuators, sensors, and scene.
---

# Xacro to MuJoCo

Use the top-level source description as the authority for geometry, frames, inertia and limits. Inspect the project's existing generator and scenes first. Keep generated robot XML separate from hand-authored scenes. Set `SKILL` to the directory containing this file, normally `${CODEX_HOME:-$HOME/.codex}/skills/xacro-to-mujocom`.

## Regenerate Edgerunner

From the Edgerunner workspace root, prefer its maintained generator for the standard robot. Run this when regeneration is requested. It rewrites only the three XML files in `src/edgerunner_mujoco/models/`.

```bash
python3 src/edgerunner_mujoco/scripts/generate_mjcf.py
.venv/bin/python "$SKILL/scripts/check_mjcf.py" --edgerunner \
  src/edgerunner_mujoco/models/edgerunner.xml \
  src/edgerunner_mujoco/scenes/flat_ground.xml
```

Use a ROS-sourced Python with `xacro`, PyYAML and `ament_index_python` for expansion. In this workspace, source `/opt/ros/lyrical/setup.bash` if needed. The MuJoCo virtual environment can run the checks even when it lacks PyYAML. Both generators resolve `$(find edgerunner_description)` against the source tree, so a stale installed copy need not be rebuilt.

For an isolated port, use the bundled [generator](scripts/generate_mjcf.py) with a fresh destination. This reproduces the current Edgerunner model and [flat ground scene](assets/flat_ground.xml).

```bash
OUT="$(mktemp -d)"
python3 "$SKILL/scripts/generate_mjcf.py" \
  src/edgerunner_description/urdf/edgerunner.urdf.xacro \
  --output "$OUT" --base free --wheel left_wheel_link --wheel right_wheel_link --flat-ground
.venv/bin/python "$SKILL/scripts/check_mjcf.py" --edgerunner \
  "$OUT/models/edgerunner.xml" "$OUT/scenes/flat_ground.xml"
```

Keep the free `root_joint` on its lightweight `root_link` wrapper. The welded `base_link` retains its physical inertia and IMU. The 2 ms `implicitfast` step and joint stop parameters are tuned together for this robot.

For an expanded Edgerunner URDF outside the package, substitute its path and add `--package src/edgerunner_description`. Plain URDF conversion needs only Python's standard library.

## Port another robot

1. Identify the entry point, Xacro arguments, source packages, root attachment, driven joints, IMU frame and intended output directory. Read the actual description before choosing options. A macro library alone cannot produce a robot.
2. Run the bundled generator with the source path, `--output` and `--base fixed` or `--base free`. Pass `--arg name:=value` for each Xacro override. The nearest enclosing `package.xml` is discovered automatically. Repeat `--package /path/to/package` for additional source packages referenced by includes or mesh URIs.
3. For a floating base, set `--height` to the root z in metres at the intended starting pose. With fitted wheels, omitting it places the lowest wheel 1 mm above the floor at zero joint angles. Use `--wheel LINK` only for an axis-aligned, uniformly scaled OBJ wheel whose thin axis matches the axle. Leave existing cylinder collisions alone. Set `--imu-link LINK` if the IMU belongs somewhere other than `base_link` or the root.
4. Use a separate output directory per robot. The generator writes `models/<robot>.xml`, `models/actuators.xml` and `models/sensors.xml`. Add `--flat-ground` to create a missing `scenes/flat_ground.xml`. Existing scenes stay untouched. Check their include paths. Use `--replace-models` only to regenerate known outputs. Mesh references are relative to the output, so generate at the final location or recompute them after moving files.

The helper maps fixed joints to welded child bodies, continuous and revolute joints to hinges, and prismatic joints to slides. It keeps URDF inertials, converts fixed-axis RPY to wxyz quaternions, and rotates inertia tensors into link frames. It handles boxes, spheres, cylinders and MuJoCo-compatible meshes. Separate visuals have no contact. Materials, ROS plugins, transmissions and controller logic require separate treatment if relevant.

The Edgerunner convention adds an IMU and one direct motor per moving joint in depth-first order. Both control and force clamp to the source effort. Controllers must enforce the `<joint>_velocity_limit` numeric metadata themselves. For passive or coupled joints, mimic constraints, missing inertias or limits, or other unsupported semantics, adapt a project-local generator to the actual mechanism before claiming fidelity. Preserve fixed frames, joint signs, mesh scales and source limits. Avoid hand edits to generated XML.

## Verify the port

Run [check_mjcf.py](scripts/check_mjcf.py) with Python containing MuJoCo and NumPy on the robot XML and each relevant scene. It loads each path independently, runs forward dynamics, checks the sensor and motor interfaces, and steps once at each command extreme. Use `--edgerunner` only for the original baseline of 17 positions, 16 velocities, 10 motors, 33 sensors, 40 sensor values, 50 Nm and 10 rad/s. Adapt checks for custom interfaces or scenes with extra mechanisms.

Compare joint order, axes, ranges, inertias, effort and velocity values against the expanded source. Check initial contacts and ground clearance. Report the outputs, regeneration command, validation results, approximations and any unverified behavior. A successful step alone does not demonstrate long-term stability.
