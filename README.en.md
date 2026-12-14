# Rusty Blueprint

[Versione italiana — documentazione principale](README.md)

## System Overview

Rusty is a two-wheeled self-balancing robot. The ROS 2 workspace under `src/`
contains the URDF/Xacro robot description, RViz configuration, and Gazebo bringup.
It also contains the MuJoCo model and flat-ground scene used by the Python PPO
training environment.

## Subdirectories & System Boundaries

- [rusty_training](./rusty_training/README.md) trains a policy to balance in
  place, fine-tunes it for waypoint navigation, and replays checkpoints in
  MuJoCo. [rusty_training/train/train_ppo.py:build_model]
  [rusty_training/visualize.py:main]
- Under `src/`, the Gazebo launch file takes its Xacro and RViz configuration
  from `rusty_description`. The MuJoCo scene includes its own robot model, whose
  source-tree copy points at `../../rusty_description/meshes`. At install time
  `rusty_mujoco` copies those meshes into `share/rusty_mujoco/meshes` and
  rewrites the installed model's `meshdir` to `../meshes`, so an installed
  model needs no `rusty_description` at run time.
  [src/rusty_bringup/launch/rusty_gazebo.launch.xml:urdf_path]
  [src/rusty_bringup/launch/rusty_gazebo.launch.xml:rviz_config_path]
  [src/rusty_mujoco/scenes/flat_ground.xml:include]
  [src/rusty_mujoco/models/rusty.xml:meshdir]

## Global Invariants

- Balance and navigation share a 32-element observation and a two-element
  wheel action. Stage 2 can warm-start from a stage 1 checkpoint.
  [rusty_training/envs/rusty_env.py:RustyEnv.__init__]
  [rusty_training/train/train_ppo.py:build_model]
- The training environment loads the source-tree flat-ground scene and
  resolves wheel joints, IMU and wheel sensors, and collision geometry by
  name. It advances two 2 ms physics steps per action.
  [rusty_training/envs/rusty_env.py:SCENE_PATH]
  [rusty_training/envs/rusty_env.py:RustyEnv.__init__]
  [rusty_training/envs/rusty_env.py:RustyEnv.step]
  [src/rusty_mujoco/models/rusty.xml:timestep]

## Global Side Effects

- Training starts simulation workers and writes checkpoints, metrics, and
  TensorBoard logs under `rusty_training/runs/` by default. The viewer reads
  those checkpoints for playback.
  [rusty_training/train/train_ppo.py:RUNS_DIR]
  [rusty_training/train/train_ppo.py:main]
  [rusty_training/visualize.py:default_checkpoint]
- The Gazebo bringup launch file extends `GZ_SIM_RESOURCE_PATH`, publishes
  the robot description, starts Gazebo, requests a model spawn, and opens RViz.
  [src/rusty_bringup/launch/rusty_gazebo.launch.xml:GZ_SIM_RESOURCE_PATH]
  [src/rusty_bringup/launch/rusty_gazebo.launch.xml:robot_state_publisher]
  [src/rusty_bringup/launch/rusty_gazebo.launch.xml:gz_sim.launch.py]
  [src/rusty_bringup/launch/rusty_gazebo.launch.xml:create]
  [src/rusty_bringup/launch/rusty_gazebo.launch.xml:rviz2]

## System Verification

From the repository root, list the ROS 2 packages with Colcon and check the
training CLI with the Python virtual environment set up. The
[environment contract](./rusty_training/envs/README.md) has a simulator
check for both policy modes.

```bash
colcon list --base-paths src
env -u PYTHONPATH .venv/bin/python -B rusty_training/train/train_ppo.py --help
```

*Versione italiana del documento: [README.md](README.md).*
