# Balance and Waypoint Navigation for rusty via PPO

* **Author:** PippoluMatt
* **Date:** 2026-12-11

## Overview

Train a PPO policy inside MuJoCo so the `rusty` two-wheeled self-balancing robot (TWSBR) first learns to stay upright, then learns to drive to a point in the world plane without falling. Everything lives in the empty `rusty_training/` directory. Two runs, one hour of wall clock each: stage 1 balances, stage 2 starts from stage 1's weights and learns waypoint navigation. The policy acts with direct wheel torque and reads the model's IMU and wheel sensors plus two simulation-only quantities: body velocity and the goal vector in the robot frame.

The concept is trainable on the code that already exists: the scene, actuators and sensors need no edits, and a hand-written pitch PD controller survives five seconds from a 10 degree tilt at every control rate from 100 Hz upward, so the task is not physically impossible for a learned policy.

## Analysis

### Reviewer Status

The EGM review swarm did not run. Two dispatch paths were attempted: a nested `egm-synthesizer` that spawned the seven reviewers, then a direct dispatch of the same seven personas. All fifteen subagent processes were killed with zero output after hanging in their reporting stage (the synthesizer's children) or after 45 minutes of "writing findings" (the direct dispatch). Per the skill, a reviewer that produces no report is `not run`, not a reviewer with zero findings.

| Reviewer | Status |
| --- | --- |
| `egm-design` | not run |
| `egm-codebase-details` | not run |
| `egm-zoom-out` | not run |
| `egm-comprehension` | not run |
| `egm-implementation-readiness` | not run |
| `egm-structural` | not run |
| `egm-inventive-catalyst` | not run |

The findings below are therefore the author's own measurements and reasoning. Each number was produced by running the actual MuJoCo model at `src/rusty_mujoco/scenes/flat_ground.xml` with MuJoCo 4.1.0 and Python 3.14; none is estimated. They should be re-checked by a Goldfish review before this brief becomes a formal design, because they were not independently audited.

### Measurement Table

| Quantity | Measured value |
| --- | --- |
| `nq` / `nv` / `nu` | 9 / 8 / 2 |
| Physics timestep / integrator | 0.002 s, `implicitfast` |
| Total mass | 2.32 kg |
| Chassis CoM above wheel axle | ~0.057 m |
| Wheel radius / half-width | 0.04999 m / 0.0295 m |
| Wheel contact lines | y = ±0.117 m |
| Chassis mesh lowest point (level) | 0.0234 m above floor |
| `mj_step` cost, one core | 3.9 µs |
| Full 5 s episode, physics only | 8.1 ms → ~120 episodes/s/core |
| Same episode with per-step base-contact check | 19.5 µs/step → 49 ms → ~21 episodes/s/core |
| Full 5 s episode with contact check plus `isfinite` | ~27 ms when the robot stays up |
| PD balance, kp=10, kd=1.0, ±20 Nm, 10° initial tilt | survives 5 s at ≥100 Hz control; falls at 62 Hz |
| Torque needed at 10° / 30° pitch | 0.11 / 0.65 Nm |
| Cascaded PD, 4 m/s request, 30 Nm clamp | 3.30 m/s average, 16.5 m travelled in 5 s, no fall |
| Straight-line goal 3.0 m, 10 cm tolerance | reached in 2.40 s |
| 2D goal with yaw law and yaw-rate damping | all tested goals reached in 1.6–2.2 s, error < 1 cm |
| Goal at floor corner (3.5, 0) with 3 m/s law | falls before arrival; the naive law overshoots at speed |

### Contradictions That Must Be Resolved Before Implementation

**1. Decimation 10 is 50 Hz, not 200 Hz, and 50 Hz falls.** At a 0.002 s timestep, `frame_skip=10` gives 50 control updates per second. The measured PD controller falls in every tested configuration at 50 Hz (2, 10, 30, 100 Nm clamps) and survives at 100 Hz and above. A PPO policy at 50 Hz would be trained to recover from a fall it cannot recover from. **Resolution:** control at 250 Hz (`frame_skip=2`) or 167 Hz (`frame_skip=3`). The earlier anchor "decimation 10 = 200 Hz" was an arithmetic error and is withdrawn.

**2. The floor is infinite; it is not an 8x8 m arena.** The plane geom has no collision boundary: a robot placed at x = 100 m still touches it. The `size="4 4"` only affects rendering. So the 4 m/s top speed does not run off an edge, and 20 m of travel in a 5 s episode is physically fine. **Resolution:** nothing to fix, but goal sampling must be bounded explicitly in code (it is not bounded by the floor), and the 8x8 m floor is a visual choice only.

**3. Chassis-ground contact does not happen until the robot is almost horizontal.** Static geometry: the chassis lowest point stays 18–23 mm above the floor from 0° to 80° of pitch, reaches 11.5 mm at 80°, 5.3 mm at 85°, and only touches at ~89–90°. A PD controller with a 60 Nm clamp can hold the robot at **80° pitch for the full 5 s episode**, travelling 110 m, without ever triggering the contact-based fall. **Resolution:** contact is a correct *fall* definition but a weak *bounding box*. Either add a secondary termination on |pitch| (any value you like, e.g. 45°) or accept that the policy can explore a nose-down pose indefinitely. This is the single largest reward-hacking risk in the plan and the user must choose.

**4. Roll is not a controllable axis.** Tipping about one wheel contact line needs ~67° of roll because the wheels are 0.234 m apart, and the chassis is 36 mm above the floor even at 90° roll. The robot cannot fall sideways in practice, and the policy cannot use roll to steer. **Resolution:** do not allocate action or reward weight to roll; yaw is produced by differential wheel torque.

**5. The accelerometer reads zero when the robot is in free fall and ~9.81 m/s² on body z when standing.** It measures proper acceleration in the IMU site frame, so it duplicates part of the orientation signal and adds contact-phase information. It is usable but not a substitute for velocity.

**6. The URDF says 1 rad/s, the task needs 80 rad/s.** `src/rusty_description/urdf/assemblies/wheels.urdf` declares `limit effort="100.0" velocity="1.00"`, and the generator copies it into MJCF as a `<numeric>` node that no engine enforces. Nothing in MuJoCo blocks 4 m/s; the contradiction is documentary. **Resolution:** treat the MJCF as authoritative for training, and do not hand-edit generated `models/*.xml`; if a realistic speed limit is wanted, change the xacro and regenerate, or clamp in the environment.

**7. ±100 Nm is 150× the torque needed at 30° pitch.** Left as-is, the action space is mostly unusable range and the policy will learn to depend on torques the physical robot does not have. **Resolution:** scale actions to a chosen maximum (20–30 Nm measured sufficient for balance and for 3.3 m/s tracking) inside the environment, and keep `ctrlrange` untouched.

**8. Stage 1's optimum is "stand still", which is the correct stage-1 answer and a poor stage-2 initialization.** Holding x≈0 for 5 s is achievable (measured drift under 11 cm from a 1 m displacement, wheel travel only 2.2 rad). It teaches balance but gives no forward-velocity signal. **Resolution:** stage 2 must not rely on stage-1 exploration; keep a non-zero initial entropy coefficient, a progress reward, and a lower learning rate on the fine-tune.

**9. The requested metric is biased by the termination rule.** Pitch RMS computed only over steps that survived contact excludes exactly the high-pitch states the metric is meant to catch. Falls per 1000 steps also needs a denominator: steps across all evaluated episodes, including the final partial episode. **Resolution:** define both precisely in the evaluation code (RMS over all logged steps in completed and truncated episodes; falls = episodes ending in termination, divided by total steps, multiplied by 1000).

**10. Throughput math.** One core gives ~25k policy steps/s at 250 Hz with observation building; 16 parallel environments saturate 16 of the 20 cores. The PPO update is not free: for a 64×64 MLP with `n_steps=2048`, 5 epochs and batch 512, update cost is comparable to rollout cost. Expect 10–20 M environment steps in one hour, not hundreds of millions. Checkpointing and evaluation reduce that further; evaluation every few rollouts is cheap because it runs 20 short episodes.

**11. Determinism.** Seeds must be set for NumPy, Torch, the environment, and the action-space sampler. `SubprocVecEnv` workers each need their own seed; SB3's `set_random_seed` plus per-env `env.reset(seed=...)` is sufficient. Bit-exact reproducibility on GPU is not guaranteed by CUDA kernels; record the seed and accept small numeric drift.

**12. GPU versus CPU.** The network is tiny (obs ~30, two actions). GPU launch overhead per minibatch frequently exceeds the compute on this size, and the RTX 2070 has 8 GB, which is irrelevant here. The measured bottleneck is physics, which is CPU-only. **Resolution:** run PPO on CPU with 16 subprocess environments; use the GPU only if a profile shows the update dominating.

**13. Generated model files must stay generated.** `src/rusty_mujoco/README.md` forbids hand-editing `models/*.xml`. Nothing in this plan needs a model edit: torque scaling and termination live in the environment. If sensors are added later (lidar), they go through the xacro-to-mujocom generator.

**14. A second stage that changes the observation dimension cannot warm-start.** SB3 `PPO.load` requires identical observation and action spaces. **Resolution:** keep one 30-dimensional observation vector in both stages; stage 1 feeds zeros in the goal slots.

**15. Episode length and goal distance interact with the success criterion.** A 3 m straight-line goal is reachable in 2.4 s, so most of a 5 s episode is unused after success. Either terminate on success or keep the episode running for stability measurement; both are defensible, but the choice must be fixed before training because it changes the return distribution.

## Goals vs. Non-Goals

* **In-Scope Goals**
  * One `gymnasium.Env` over the existing `flat_ground.xml`, 250 Hz control, direct wheel torque.
  * Stage 1: survive 5 s episodes from randomized initial tilt without chassis-ground contact.
  * Stage 2: from stage-1 weights, reach a world-frame goal within 0.10 m inside a 5 s episode, starting from rest at the origin.
  * Privileged observations for this simulation-only round: body-frame linear velocity and goal vector.
  * Deterministic periodic evaluation reporting pitch RMS, falls per 1000 steps, success rate and time to goal.
  * Checkpoints and TensorBoard logs under `rusty_training/runs/`; early stop on metric plateau; a wall-clock budget per run.
* **Out-of-Scope Non-Goals**
  * Lidar, obstacle avoidance, terrain, friction or mass randomization.
  * Real-robot export (TorchScript/ONNX) and the sim-to-real gap.
  * A classical LQR/PID baseline as a deliverable.
  * Changing the MuJoCo model, scene or URDF.
  * Enforcing the 1 rad/s URDF metadata value.

## Alternatives Weighed

* **Velocity setpoint action** — rejected by author: the user explicitly wants direct torque, and a hidden inner loop would have to be reproduced on the real robot.
* **Single training run with a combined reward** — rejected by author: with a one-hour budget, a combined reward most often collapses to standing still.
* **Two runs with stage 2 from random initialization** — rejected by author: warm start is the cheaper option and preserves the balance skill.
* **±30° pitch termination** — rejected by author in favor of chassis contact, but the measurements above show contact alone permits 80° poses; a pitch guard is an open decision.
* **New or larger scene for far goals** — rejected by author: the existing floor is sufficient because it is collision-infinite; goals are bounded in code instead.
* **Hand-editing `models/actuators.xml` to shrink `ctrlrange`** — rejected: generated file; torque scaling belongs in the environment.
* **VecNormalize for observation scaling** — rejected: fixed analytic scales keep stage-1 statistics valid for the stage-2 warm start without copying statistics.
* **GPU PPO** — rejected on measurement: the network is too small for GPU launch overhead to pay off; physics is the bottleneck and is CPU-only.

## Key Decisions & Staging for Next Steps

**Environment contract**

| Element | Decision |
| --- | --- |
| Model | `src/rusty_mujoco/scenes/flat_ground.xml`, unmodified |
| Physics | timestep 0.002 s, `frame_skip=2` → 250 Hz control |
| Action | `Box(-1, 1, (2,))`, multiplied by 25 Nm, clipped to `ctrlrange` |
| Observation | 30 dims, identical in both stages: quat(4), gyro/10(3), accel/10(3), wheel pos/10(2), wheel vel/80(2), torque/25(2), pitch(1), roll(1), gravity in body frame(3), body velocity/4(3), previous action(2), goal vector in base frame/5(2), goal distance/5(1), sin/cos goal bearing(2), contact flag(1) |
| Stage-1 goal slots | zeros |
| Termination | `base_link_geom`–`floor` contact, non-finite state, or 5 s truncation |
| Success | stage 2 only, distance < 0.10 m |
| Reset randomization | position ±0.1 m, yaw ±0.2 rad (stage 2: full yaw), pitch ±3°, roll ±2°, small velocity noise, spawn 2 mm high |
| Goal sampling | uniform disc radius 0.5–3.0 m, stage 2 only |

**Reward skeleton** — stage 1: alive (0.8) + upright `cos(pitch)` (0.6) − pitch-rate² (0.02) − body-velocity² (0.05) − torque² (0.002) − action-delta² (0.01). Stage 2: progress toward goal (30 per metre) + alive (0.1) + upright (0.1) + success bonus (50) − fall penalty (10) − the same regularizers − speed-cap penalty above 4 m/s.

**PPO configuration:** `n_steps=2048`, `batch_size=512`, `n_epochs=5`, `gamma=0.997`, `gae_lambda=0.95`, `clip_range=0.2`, `ent_coef=0.005`, `lr=3e-4` (stage 2: `1e-4`), 64×64 MLP, 16 `SubprocVecEnv` workers, CPU.

**Evaluation protocol:** every 5 rollouts, 20 deterministic episodes with fixed seed; report mean return, mean episode length, pitch RMS (all steps), falls per 1000 steps (falls ÷ total steps × 1000), success rate and mean time to goal. Early stop after 8 evaluations without improvement of the stage score beyond 0.01, not before 15 minutes.

**Files to create**

| Path | Purpose |
| --- | --- |
| `rusty_training/envs/rusty_env.py` | Gymnasium environment over the existing scene |
| `rusty_training/train/callbacks.py` | Evaluation, checkpoint, deadline and early-stop callbacks |
| `rusty_training/train/train_ppo.py` | CLI: `--stage {1,2} --minutes N --envs N --init PATH` |
| `rusty_training/runs/stage1_<stamp>/` | Checkpoints, `best_model.zip`, TensorBoard event files |
| `rusty_training/runs/stage2_<stamp>/` | Same for the navigation stage |
| `rusty_training/README.md` | How to install and run both stages |

**Next step for `/egm-draft`:** settle the open pitch-guard question (item 3 of the contradictions above), then turn this skeleton into the formal design. The code path is otherwise fully specified.

### Implemented and Measured

The plan above was implemented in `rusty_training/` and both stages were trained. The build changed four decisions because the first attempt failed and the measurements said why.

| Change | Reason |
| --- | --- |
| Control at 250 Hz (decimation 2), not 50 Hz | The anchor's "decimation 10 = 200 Hz" was arithmetic: it is 50 Hz, and at 50 Hz a hand-written PD falls in every tested configuration. |
| Rotor armature 0.01 kg m² and damping 0.05 Nm s/rad applied at run time | The generated MJCF has zero on both hinges. Without them a torque command drove a wheel to 3000+ rad/s in one step, MuJoCo diverged and the PPO value loss reached 1e21. The generated XML was not edited. |
| Termination on \|pitch\| > 30°, not only chassis contact | Contact is reached only near 90° of pitch. With contact-only termination the stage-2 policy learned to drive at 35° of lean, because leaning is what accelerates a TWSBR and the 0.05 upright penalty did not pay for it. Success rose to 0.95 while pitch RMS reached 35°. With the 30° limit the same task trains to 1.00 success at 20° RMS. |
| Separate reward weights per stage | Stage 1's per-step survival reward carried into stage 2 makes standing still worth 1750 against 840 for reaching a 3 m goal in 500 steps, so the fine-tune learns not to move. Stage 2 removes the survival reward, adds a per-step time cost, and pays 60 per metre of progress plus a 200 success bonus. |

Results, deterministic evaluation, fixed seeds, `randomize=False`:

| Stage | Budget | Checkpoint | Episodes | Success | Pitch RMS | In ±30° band | Falls / 1000 steps | Time to goal |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 1 balance | 60 min budget | `runs/stage1_final/best_model.zip` | 100 | — | 0.71° | 100 % | 0.0 | — |
| 2 navigation | 60 min | `runs/stage2_*/stage2_30000000_steps.zip` | 100 | 1.00 | 25.6° | 100 % | 0.00 | 1.19 s |

Goal bearing sweep at 2 m radius (24 bearings, every 15°) with the delivered checkpoint: 24/24 succeeded. Distance sweep: 8/8 at 0.10 m, 7/8 at 0.5 m, 8/8 at 1.0 m, 8/8 at 2.0 m, 8/8 at 3.0 m. Top speed reached in the 3 m run: 3.57 m/s against the 4 m/s target; pitch stayed within −27.1° to 0°. Stage-1 policy holds 1250/1250 steps with 0.71° RMS pitch over 100 episodes.

Throughput: 16 parallel environments at 250 Hz give about 15 000 environment steps/s with evaluation running, so one hour covers roughly 50 M steps. Evaluation, checkpointing and TensorBoard logging are included in that figure.

Artifacts: `rusty_training/envs/rusty_env.py`, `rusty_training/train/{train_ppo,callbacks,evaluate,play,report}.py`, `rusty_training/README.md`, runs under `rusty_training/runs/`.
