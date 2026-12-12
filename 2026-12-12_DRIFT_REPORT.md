## README.md

- The Gazebo launch file looks up `rusty_description` and invokes `xacro`. The bringup manifest omits both runtime dependencies. Add the declarations to support manifest-driven installation. [src/rusty_bringup/launch/rusty_gazebo.launch.xml:urdf_path] [src/rusty_bringup/launch/rusty_gazebo.launch.xml:robot_description] [src/rusty_bringup/package.xml:exec_depend]
- The model boundary omits the installed mesh layout. The MuJoCo CMake install copies the description meshes into the MuJoCo package and rewrites the installed model's `meshdir` to `../meshes`. Document this layout alongside the source-tree dependency. [src/rusty_mujoco/CMakeLists.txt:install] [src/rusty_mujoco/models/rusty.xml:meshdir]

## rusty_training/README.md

- The output table lists an exact interval of 2 million environment steps. The callback runs every `max(1, 2_000_000 // envs)` vector steps, so three workers save on step 1,999,998. Describe the frequency as approximate. [rusty_training/train/train_ppo.py:--envs] [rusty_training/train/train_ppo.py:main]
- The playback example supplies a shell glob to the single-value `--model` option. The example works with one matching checkpoint, while multiple matches produce extra arguments. Show one explicit checkpoint path. [rusty_training/visualize.py:--model]
- The playback interface omits `--seed`, `--no-randomize`, `--stochastic`, `--speed`, `--free-camera`, and the interactive key bindings. Add the controls to the playback section, including that disabling body-pose randomization still leaves seeded wheel-angle sampling. [rusty_training/visualize.py:main] [rusty_training/visualize.py:ViewerControls.on_key] [rusty_training/envs/rusty_env.py:RustyEnv._reset_pose]

## rusty_training/envs/README.md

- The `step()` interface lists the fall flag and episode statistics in prose. The returned keys are `info["fell"]` and `info["stats"]`. Spell out the keys so callers can retrieve them directly. [rusty_training/envs/rusty_env.py:RustyEnv.step]
- The reward contract omits the horizontal speed penalty above 4 m/s in both modes and the stage 2 progress term based on the change in projected body-frame goal distance. Document both, including that speed above 4 m/s reduces reward. [rusty_training/envs/rusty_env.py:MAX_SPEED] [rusty_training/envs/rusty_env.py:RustyEnv._goal_vector] [rusty_training/envs/rusty_env.py:RustyEnv.step]
- The 5-second horizon depends on the source model's 2 ms timestep. Simulation time uses the loaded timestep, while the 1,250-step cap uses a separate 2 ms literal. Document the coupling or derive the cap from the loaded timestep so a scene change preserves the intended duration. [rusty_training/envs/rusty_env.py:EPISODE_STEPS] [rusty_training/envs/rusty_env.py:RustyEnv.__init__] [src/rusty_mujoco/models/rusty.xml:timestep]

## rusty_training/train/README.md

- The contract describes plateau checks. The early-stop callback looks for `model.callback`, which the installed Stable-Baselines3 leaves unset. A local callback initialization probe confirmed that the tracker lookup returns `None`. Inject the tracker directly and advance patience once per new evaluation. The current callback would count the same result on successive training steps if the tracker were reachable. [rusty_training/train/callbacks.py:StageEarlyStopCallback._on_step] [rusty_training/train/callbacks.py:_find_tracker]
- The contract describes episode-return logging. `EpisodeMetricsCallback` requires `info["episode"]["r"]`. The training vector environment creates `RustyEnv` instances without a `Monitor` wrapper, and a terminal-step probe confirmed that they return `info["stats"]` with no `episode` entry. Use the environment's episode statistics or wrap the training environments in Stable-Baselines3's `Monitor`. [rusty_training/train/train_ppo.py:make_vec_env] [rusty_training/train/callbacks.py:EpisodeMetricsCallback._on_step] [rusty_training/envs/rusty_env.py:RustyEnv.step]
- The report hardcodes “20 episodes” in its final-evaluation heading even though the trainer accepts `--eval-episodes`. A one-episode fixture reproduced the label. Read the stored `episodes` field for the heading. [rusty_training/train/train_ppo.py:--eval-episodes] [rusty_training/train/evaluate.py:Evaluator.run] [rusty_training/train/report.py:main]
