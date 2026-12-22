# rusty — MuJoCo Model

Generated from `rusty_description` by the `xacro-to-mujocom` generator. Do not hand-edit
`models/rusty.xml`, `models/actuators.xml` or `models/sensors.xml`; change the xacro and
regenerate.

## Files

| Path | Description |
|------|-------------|
| `models/rusty.xml` | Robot body tree, inertials, geoms, free root joint |
| `models/actuators.xml` | One torque motor per wheel joint |
| `models/sensors.xml` | IMU on `imu_link`, per-joint position/velocity/torque |
| `scenes/flat_ground.xml` | Hand-authored flat-ground scene including the model |

## Regenerate

```bash
python3 .agents/skills/xacro-to-mujocom/scripts/generate_mjcf.py \
  src/rusty_description/urdf/rusty.urdf.xacro \
  --output src/rusty_mujoco --base free --imu-link imu_link \
  --wheel left_wheel_link --wheel right_wheel_link --flat-ground --replace-models
```

Source ROS first so `xacro` is importable (`source /opt/ros/lyrical/setup.bash`).

## Validate

```bash
.venv/bin/python .agents/skills/xacro-to-mujocom/scripts/check_mjcf.py \
  src/rusty_mujoco/models/rusty.xml src/rusty_mujoco/scenes/flat_ground.xml
```

## Model interface

| Quantity | Value |
|----------|-------|
| `nq` / `nv` | 9 / 8 (free root 7/6, two hinges) |
| Motors | `right_wheel_joint`, `left_wheel_joint` |
| `ctrl` | Joint torque (Nm), clamped to ±100 by `ctrlrange`/`forcerange` |
| Sensors | 9 (16 values): IMU quaternion/gyro/accel, per-wheel position, velocity, applied torque |
| Timestep / integrator | 0.002 s, `implicitfast` |

MuJoCo has no actuator velocity limit, so the URDF value ships as
`<numeric name="<joint>_velocity_limit" data="80"/>`; the controller must clamp commands.

## Source mapping

- Wheels are meshes in the URDF but cylinders here: 0.04999 m radius, 0.0295 m half-width,
  axis +y. Visuals share the collision geom, so there are no separate visual-only geoms.
- `root_link` is a massless-body workaround carrying the free joint; `base_link` keeps the
  URDF mass, centre of mass, inertia and the IMU.
- Fixed joints (`base_imu_joint`, `base_lidar_joint`) are welded into bodies.
- Spawn height places the lowest wheel surface 1 mm above the floor (no initial contact).
- `base_link`, `imu_link` and `lidar_link` keep their full collision meshes.
