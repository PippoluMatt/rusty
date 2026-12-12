# PPO training and evaluation

## Overview

This directory turns the [Gymnasium environment](../envs/README.md) into PPO training and evaluation workers. Stage 1 trains balance in place. Stage 2 fine-tunes a checkpoint for waypoint navigation.

## Interface

- `train_ppo.py` accepts `--stage 1` or `--stage 2`. Other flags control time budget, worker count, seed, warm-start checkpoint, output location, evaluation cadence, and stopping thresholds. `build_model()` returns the CPU PPO model and the subprocess environment created by `make_vec_env()`. [train_ppo.py:--stage] [train_ppo.py:main] [train_ppo.py:build_model] [train_ppo.py:make_vec_env]
- `Evaluator.run()` and the one-shot `evaluate()` report mean return and length, pitch RMS and fraction in band, falls per 1,000 steps, success rate, mean time to goal, and the episode count. `stage_score()` supplies the checkpoint selection score. [evaluate.py:Evaluator.run] [evaluate.py:evaluate] [evaluate.py:stage_score]
- The callback chain uses `EvalAndTrack`, `DeadlineCallback`, `StageEarlyStopCallback`, and `EpisodeMetricsCallback` for periodic evaluation, wall-clock stopping, plateau checks, and episode-return logging. [train_ppo.py:main] [callbacks.py:EvalAndTrack] [callbacks.py:DeadlineCallback] [callbacks.py:StageEarlyStopCallback] [callbacks.py:EpisodeMetricsCallback]
- `report.py RUN_DIR [RUN_DIR ...]` prints a Markdown report from the run's configuration, evaluation history, final evaluation, and optional delivery record. [report.py:main] [report.py:summarise]

## Invariants

- Stage 1 selects balance and stage 2 selects navigation. Without `--init`, stage 2 loads the stage 1 `best_model.zip` with the latest modification time under `runs/`. It exits with status 2 when no candidate exists. [train_ppo.py:build_model] [train_ppo.py:--init] [train_ppo.py:main]
- Evaluation starts one forked worker per episode, seeds each worker with its index plus the base seed, disables body-pose randomization, and asks the model for deterministic predictions. Pitch, fall, and success metrics accumulate through each worker's first episode. Mean return can include rewards from auto-reset workers while other workers finish. [evaluate.py:Evaluator.__init__] [evaluate.py:Evaluator.run]
- Stage 1 scores `eval_length - pitch_rms_deg`. Stage 2 scores `100 * success_rate - falls_per_1000_steps - 0.05 * pitch_rms_deg`. Higher scores rank first. The evaluation callback evaluates at most once per scheduled nonzero rollout count and updates its best checkpoint only when the score improves by more than `1e-9`. [evaluate.py:stage_score] [callbacks.py:EvalAndTrack._on_step]
- The report ranks stage 1 history by longest evaluation length, then lowest pitch RMS. It ranks stage 2 history by highest success rate, then lowest fall rate and pitch RMS. Missing JSON files leave the corresponding data absent from the report. [report.py:summarise] [report.py:read]

## Side Effects

- The training entry point sets numerical-library thread defaults and limits Torch to one thread. A run starts simulation workers and writes `config.json`, TensorBoard logs, periodic checkpoints, `final_model.zip`, and `final_eval.json` in its output directory. [train_ppo.py:_var] [train_ppo.py:torch.set_num_threads] [train_ppo.py:make_vec_env] [train_ppo.py:main]
- Periodic evaluation updates `eval_history.json` and writes `best_model.zip` when the score improves. The one-shot evaluator starts workers and closes them after evaluation. [callbacks.py:EvalAndTrack._on_step] [evaluate.py:Evaluator.__init__] [evaluate.py:evaluate]
- The report reads run files and writes Markdown to stdout. [report.py:read] [report.py:main]

## Verification

From the repository root with the training dependencies installed, check the CLI. To verify report rendering, pass the path to an existing run.

```bash
env -u PYTHONPATH .venv/bin/python -B rusty_training/train/train_ppo.py --help
python3 -B rusty_training/train/report.py path/to/existing/run
```
