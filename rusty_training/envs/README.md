# Rusty Gymnasium environment

## Overview

`RustyEnv` runs the two-wheeled robot on the repository's MuJoCo flat-ground scene. Balance training rewards staying upright in place. Navigation training rewards reaching a waypoint with the same policy input and output shapes.

## Interface

- `RustyEnv` accepts a `Mode` (`BALANCE = 1` or `NAVIGATE = 2`), an optional world-frame `(x, y)` goal, pose randomization, a reward configuration, a render mode, and a seed. [rusty_env.py:Mode] [rusty_env.py:RustyEnv.__init__]
- `reset()` returns an observation and `info["goal"]`. `step(action)` returns an observation, reward, termination and truncation flags, and an `info` dict with keys `pitch`, `roll`, `speed`, `distance`, `fell` (fall or runaway), `runaway`, `success`, and `stats` (the `EpisodeStats` record). [rusty_env.py:RustyEnv.reset] [rusty_env.py:RustyEnv.step] [rusty_env.py:EpisodeStats]
- `set_goal((x, y), restart_horizon=True)` moves the goal of the running episode without resetting the robot, so playback tools can chain waypoints; it raises in balance mode and restarts the step counter unless told not to. [rusty_env.py:RustyEnv.set_goal]
- `RewardConfig.stage1()` and `stage2()` provide reward presets. `as_dict()` exports their weights for run metadata. `make_env(mode, seed, **kwargs)` returns a zero-argument factory for vectorized training. [rusty_env.py:RewardConfig.stage1] [rusty_env.py:RewardConfig.stage2] [rusty_env.py:RewardConfig.as_dict] [rusty_env.py:make_env]
- `render()` synchronizes the human-mode viewer. `close()` releases it. [rusty_env.py:RustyEnv.render] [rusty_env.py:RustyEnv.close]

## Invariants

- Both modes use a 32-element `float32` observation and two `float32` actions in `[-1, 1]`, ordered right wheel then left. Each action is clipped and scaled by 25 N·m. Balance mode encodes the five goal observation values at indices 26 through 30 as `(0, 0, 0, 0, 1)`. [rusty_env.py:RustyEnv.__init__] [rusty_env.py:RustyEnv._build_obs] [rusty_env.py:RustyEnv.step] [../../src/rusty_mujoco/models/actuators.xml:right_wheel_joint] [../../src/rusty_mujoco/models/actuators.xml:left_wheel_joint]
- Each control step advances `CONTROL_DECIMATION` physics steps of the loaded model's own `timestep`; the episode horizon is `round(5 s / control step)` computed from that timestep, 1,250 control steps at the shipped 2 ms. A scene with a different timestep keeps the 5 s duration instead of a fixed step count. [rusty_env.py:episode_steps] [rusty_env.py:RustyEnv.__init__] [rusty_env.py:RustyEnv.step] [../../src/rusty_mujoco/models/rusty.xml:timestep]
- A fixed goal takes precedence. Navigation otherwise samples a radius uniformly between 0.5 m and 3.0 m and an angle uniformly around the spawn point. Wheel angles are sampled at reset even with pose randomization disabled. [rusty_env.py:RustyEnv._reset_pose]
- Chassis-floor contact, absolute pitch above 30°, non-finite position or velocity, or wheel speed above 200 rad/s terminates the episode. The horizon, navigation success at a goal distance below 0.10 m, or a world coordinate outside ±20 m truncates it. Both flags can occur on the same step. [rusty_env.py:RustyEnv._fallen] [rusty_env.py:RustyEnv.step]
- `info["fell"]` includes runaway for evaluation. `EpisodeStats.fell` tracks contact, excess pitch, and non-finite state. [rusty_env.py:RustyEnv.step]

## Reward

Each step pays `alive + upright * cos(pitch) - time_step`, then subtracts the
out-of-band pitch term, `pitch_rate * gyro_y²`, `linear_velocity * min(speed, 10)²`,
`yaw_rate²`, `torque * Σa²`, and `action_delta * mean((a - a_prev)²)`. Two terms
matter beyond that line:

* Overspeed, both modes: `overspeed * (speed - 4.0)` whenever the horizontal
  body-frame speed exceeds `MAX_SPEED = 4 m/s`. Any speed above 4 m/s lowers
  the reward.
* Progress, navigation only: `progress * (d_prev - d)`, where `d` is the norm
  of the goal vector projected into the body frame, `R[:2, :2].T @ (goal - pos)`.
  Moving away from the goal is negative. Reaching within `SUCCESS_RADIUS` adds
  `success`; a fall subtracts `fall`.

Stage 1 keeps `time_step = 0`; stage 2 sets it to 0.1 and drops `alive` to zero.
[rusty_env.py:MAX_SPEED] [rusty_env.py:RustyEnv._goal_vector] [rusty_env.py:RustyEnv.step]

## Side Effects

- Construction reads the flat-ground scene and referenced model assets and sets the loaded wheel armature to 0.01 kg·m² and damping to 0.05 N·m·s/rad in memory. [rusty_env.py:SCENE_PATH] [rusty_env.py:RustyEnv.__init__] [rusty_env.py:WHEEL_ARMATURE] [rusty_env.py:WHEEL_DAMPING]
- Reset updates the simulator state, goal, and episode bookkeeping. Stepping writes the wheel controls, advances physics, and updates the same `EpisodeStats` object until the next reset. The environment factory also seeds the action space. [rusty_env.py:RustyEnv._reset_pose] [rusty_env.py:RustyEnv.step] [rusty_env.py:make_env]
- Human rendering opens a passive MuJoCo window on the first render call. [rusty_env.py:RustyEnv.render]

## Verification

From the repository root with the training dependencies installed, run the Gymnasium API checker for both modes.

```bash
PYTHONPATH=rusty_training .venv/bin/python -B - <<'PY'
from gymnasium.utils.env_checker import check_env
from envs.rusty_env import Mode, RustyEnv

for mode in Mode:
    env = RustyEnv(mode=mode)
    try:
        check_env(env, skip_render_check=True)
    finally:
        env.close()
PY
```
