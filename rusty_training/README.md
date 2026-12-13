# rusty_training — PPO balance and waypoint navigation

## Overview

Reinforcement learning for the `rusty` two-wheeled self-balancing robot, using
the MuJoCo model in `../src/rusty_mujoco`. Two PPO stages share one policy
layout so the second can start from the first.

## Interface

- `./install.sh` provisions the training environment. Set `VENV_DIR`,
  `REQUIREMENTS`, or `PYTHON_BIN` to override the defaults.
  [install.sh:VENV_DIR] [install.sh:REQUIREMENTS] [install.sh:PYTHON_BIN]
- `visualize.py` plays back a PPO checkpoint. Use `--model` to select the
  checkpoint, `--stage` to override the inferred mode, and `--goal X Y` to
  set a world-frame waypoint in navigation mode. Set `--headless --steps N`
  for bounded playback without a display.
  [visualize.py:--model] [visualize.py:--stage] [visualize.py:--goal]
  [visualize.py:--headless] [visualize.py:--steps]
- [Environment](./envs/README.md) defines the model inputs, wheel actions,
  rewards, and episode boundaries. [envs/rusty_env.py:RustyEnv]
- [Training and evaluation](./train/README.md) runs PPO, selects
  checkpoints, evaluates policies, and renders run reports.
  [train/train_ppo.py:main] [train/evaluate.py:evaluate] [train/report.py:main]

## Invariants

- The installer requires Python 3.10 or later and an existing requirements
  file. It reuses a target virtual environment with an executable `pip`.
  [install.sh:PYTHON_BIN] [install.sh:REQUIREMENTS] [install.sh:PIP]
- Playback loads a CPU PPO policy and requires a 32-element observation
  shape. Without `--model`, it chooses the most recently modified
  `best_model.zip` found recursively under `runs/`. Stage comes from
  `--stage`, then the adjacent `config.json`, then the checkpoint directory
  name. [visualize.py:load_policy] [visualize.py:default_checkpoint]
  [visualize.py:infer_stage] [visualize.py:main]
- Stage 1 uses balance mode and stage 2 uses navigation mode. Training and
  playback share the same environment for observations and torque scaling.
  [train/train_ppo.py:build_model] [visualize.py:main]
  [envs/rusty_env.py:RustyEnv.__init__] [envs/rusty_env.py:RustyEnv.step]

## Side Effects

- The installer clears `PYTHONPATH` in its process, creates the virtual
  environment when needed, installs dependencies with `pip`, and checks the
  installed packages. [install.sh:PYTHONPATH] [install.sh:VENV_DIR] [install.sh:PIP]
- Playback reads a checkpoint, advances the simulation, and prints completed
  episode summaries. Interactive mode opens a MuJoCo window and updates its
  camera, overlay, and navigation goal markers.
  [visualize.py:load_policy] [visualize.py:run_episodes] [visualize.py:main]
- Training writes models, evaluation records, and TensorBoard logs to the
  run directory. [train/train_ppo.py:main] [train/callbacks.py:EvalAndTrack._on_step]

## Setup

```bash
./install.sh                      # creates <repo>/.venv from requirements.txt
source ../.venv/bin/activate
```

`install.sh` unsets `PYTHONPATH` on purpose: a sourced ROS overlay exposes
system Python packages that conflict with the venv.

## Train

```bash
# stage 1 — stand up and stay up, one hour of wall clock
python train/train_ppo.py --stage 1 --minutes 60 --envs 16

# stage 2 — reach a world-frame goal within 10 cm, warm-started from stage 1
python train/train_ppo.py --stage 2 --minutes 60 --envs 16
```

Stage 2 finds the newest `runs/stage1_*/best_model.zip` on its own. Pass
`--init path/to/model` to pick one explicitly.

Both stages write to `runs/stage<N>_<timestamp>/` by default.

| File | Contents |
| --- | --- |
| `config.json` | every training argument plus the reward weights used |
| `best_model.zip` | best policy by the stage score |
| `stage*_<steps>_steps.zip` | periodic checkpoints, roughly every 2M environment steps (`max(1, 2_000_000 // envs)` vector steps; exact only when `--envs` divides 2,000,000) |
| `eval_history.json` | one record per evaluation |
| `final_model.zip` | policy saved when learning ends |
| `final_eval.json` | final deterministic evaluation |
| `tb/` | TensorBoard event files |

```bash
tensorboard --logdir runs
```

## What the environment does

`envs/rusty_env.py` loads `../src/rusty_mujoco/scenes/flat_ground.xml` unchanged
and adds three things the shipped model does not have.

**Rotor inertia and damping.** The generated MJCF gives both wheel hinges zero
`armature` and zero `damping`, because the URDF it comes from has neither. A
large torque command then spins a hinge to thousands of rad/s inside one control
step and MuJoCo's solver diverges: measured `|qvel| > 3000 rad/s` and a PPO value
loss of `1e21` that never recovered. Real gearmotors have rotor inertia, so the
environment applies `armature = 0.01 kg m²` and `damping = 0.05 Nm s/rad` to the
loaded model at run time. The generated XML files are not modified.

**Torque scaling.** `ctrlrange` is ±100 Nm, about 150 times the ~0.65 Nm needed at
30° of pitch. Actions are in `[-1, 1]` and scaled by 25 Nm, which the model
measurements show is enough for 3.3 m/s of travel.

**Control rate.** Physics runs at 0.002 s with two steps per control step, so the
policy acts at 250 Hz. A hand-written pitch PD survived a 10° initial tilt at
every tested rate from 100 Hz up and fell at 62 Hz and below, so 250 Hz leaves
margin.

### Observation (32 values, identical in both stages)

| Slice | Meaning |
| --- | --- |
| 0:4 | IMU orientation quaternion (wxyz) |
| 4:7 | Gyro, rad/s ÷ 10 |
| 7:10 | Accelerometer, m/s² ÷ 10 |
| 10:12 | Right and left wheel angle, wrapped to [-π, π] |
| 12:14 | Wheel velocities, rad/s ÷ 80 |
| 14:16 | Commanded wheel torque ÷ 25 |
| 16, 17 | Pitch and roll, rad |
| 18:21 | Gravity direction in the body frame |
| 21:24 | Body-frame linear velocity ÷ 4, clipped to [-3, 3] |
| 24:26 | Previous action |
| 26:28 | Goal vector in the body frame ÷ 5, clipped to [-1, 1] (zeros in stage 1) |
| 28 | Distance to goal ÷ 5, capped at 1 (zero in stage 1) |
| 29, 30 | sin and cos of the goal bearing (0 and 1 in stage 1) |
| 31 | Chassis-floor contact flag |

The body-frame velocity and goal observations use privileged free-joint state.
A hardware implementation would need a velocity and position estimate from
odometry or a localizer, plus a goal expressed in the same frame.

### Termination, truncation, metrics

An episode terminates on chassis-floor contact, on |pitch| > 30°, on a
non-finite position or velocity, or when a wheel exceeds 200 rad/s (2.5× the
80 rad/s that 4 m/s needs). Evaluation counts all of these conditions as falls.
The truncation flag is set at 1,250 steps (5 s), on success, or when the robot
leaves a ±20 m box. Both flags can occur on the same step.

The pitch limit is necessary and was added after measurement. Chassis clearance
stays between 18 and 23 mm from 0° to 80° of pitch and only reaches the floor
near 90°, so contact alone cannot bound the pose. Without the limit the policy
learned to drive with 35° of lean: the lean is what accelerates the robot, and
the 0.05 upright penalty did not pay for it, so success rate climbed while pitch
RMS went to 35°. Terminating at 30° restores the band the task was specified
with, and the same policy then reaches 99 % of goals with 17.6° of RMS pitch.

The metrics, defined once in `train/evaluate.py`:

* `pitch_rms_deg` — RMS pitch over every step of every evaluated episode.
* `pitch_in_band` — fraction of steps with |pitch| ≤ 30°.
* `falls_per_1000_steps` — episodes that fell ÷ total steps × 1000.
* `success_rate` — stage 2 episodes that ended within 0.10 m of the goal.
* `mean_time_to_goal` — over episodes that succeeded.

Evaluation uses deterministic actions, seeded workers, and disabled body-pose
randomization. It runs 20 episodes in parallel by default. Change the count
with `--eval-episodes`.

### Reward

Stage 1 (`RewardConfig.stage1`) rewards each surviving step and staying upright,
and penalises pitch rate, body speed, torque and action changes.

Stage 2 (`RewardConfig.stage2`) removes the per-step survival reward and pays per
metre of progress toward the goal plus a success bonus, with a per-step cost.
Carrying stage 1's per-step reward into stage 2 inverts the objective: 1250 steps
of standing still scored 1750 against 840 for reaching a 3 m goal in 500 steps,
and the policy learned to stand still.

Both stages also charge `overspeed * (speed - 4 m/s)` above the 4 m/s target;
the full term list is in the [environment contract](./envs/README.md#reward).

## Results

Recorded deterministic evaluations used fixed seeds and `randomize=False`.

| Stage | Checkpoint | Episodes | Success | Pitch RMS | \|pitch\| ≤ 30° | Falls / 1000 steps | Time to goal |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1 — balance | `runs/stage1_final/best_model.zip` | 20 | — | 0.71° | 100 % | 0.0 | — |
| 2 — navigation | `runs/stage2_20261211_183032/stage2_30000000_steps.zip` | 100 | 1.00 | 25.6° | 100 % | 0.00 | 1.19 s |

The delivered stage-2 policy was chosen with `stage_score` over 100-episode
deterministic evaluations of the 30M, 40M, 50M, `final_model` and `best_model`
checkpoints. `runs/stage2_20261211_183032/delivered.json` records every number.

Goal bearing sweep at 2 m radius, every 15°: 24/24 goals reached. Distance sweep:
8/8 at 0.10 m, 7/8 at 0.5 m, 8/8 at 1.0 m, 8/8 at 2.0 m, 8/8 at 3.0 m. Top speed
reached in the 3 m run: 3.57 m/s against the 4 m/s target. Pitch stays inside
−27.1° to 0°, i.e. inside the 30° band, in every episode.

## Watch a trained policy

```bash
python visualize.py                                  # newest best_model under runs/
python visualize.py --model runs/stage2_20261211_183032/stage2_12000000_steps.zip
python visualize.py --headless --steps 400           # no display
```

`visualize.py` uses the resolved stage to choose balance or navigation mode.
In interactive playback it draws the navigation goal marker for stage 2.

Flags: `--seed N` sets the reset seed (default 0), `--no-randomize` starts
every episode from the neutral pose, `--stochastic` samples actions instead
of using the policy mean, `--speed X` sets the initial playback multiplier
(snapped to 0.1, 0.25, 0.5, 1, 2 or 4), and `--free-camera` starts without
the tracking camera. `--no-randomize` still samples both wheel angles from
the seeded generator, so consecutive episodes are not identical.

In the viewer window: SPACE pauses, R resets, D toggles
deterministic/stochastic, `+` and `-` change speed, C toggles camera
tracking; left-drag orbits and right-drag pans.

## Record a demo

`record_demo.py` renders a headless video of the delivered policy driving through
a checkpoint sequence; the output backs the clip in the [top-level
README](../README.md).

```bash
python record_demo.py                        # docs/media/rusty_checkpoints.mp4 + .gif
python record_demo.py --checkpoints "1,0; 2,1" --out /tmp/demo.mp4 --no-gif
```

The default checkpoint is the one named by a run's `delivered.json`, else the
newest `best_model.zip`; the default route is the four points in
`DEFAULT_CHECKPOINTS`, reached in 4.6 s at 0.5× slow motion. `RustyEnv` samples
one goal per reset, so on each success the script re-points the goal at the next
checkpoint and restarts the episode step counter, which would otherwise end the
episode at the 5 s horizon. Rendering is offscreen (`mujoco.Renderer`); frames
are piped to ffmpeg, which must be on `PATH` or installed as `imageio-ffmpeg`
(not part of `requirements.txt`). A fall before the last checkpoint exits with
status 1 and names the seed to retry, since a policy can fall on an untested
route.

## Files

| Path | Purpose |
| --- | --- |
| `envs/rusty_env.py` | the Gymnasium environment |
| `train/train_ppo.py` | CLI entry point, PPO configuration, run directory |
| `train/callbacks.py` | evaluation cadence, checkpointing, deadline, early stop |
| `train/evaluate.py` | deterministic evaluation and the stage score |
| `train/report.py` | Markdown summary from a run directory |
| `visualize.py` | interactive MuJoCo viewer for a checkpoint |
| `record_demo.py` | offscreen checkpoint demo rendered to MP4 and GIF |

## Verification

From the repository root, check installer syntax and the viewer CLI. The
[environment contract](./envs/README.md) has a display-free simulator check.

```bash
bash -n rusty_training/install.sh
env -u PYTHONPATH .venv/bin/python -B rusty_training/visualize.py --help
```
