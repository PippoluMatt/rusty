"""PPO training for the rusty balancing robot.

Two stages share one observation and action layout:

    python train/train_ppo.py --stage 1 --minutes 60
    python train/train_ppo.py --stage 2 --minutes 60 --init runs/stage1_*/best_model

Stage 1 learns to stand up and stay up in place. Stage 2 loads those weights and
learns to reach a goal within 10 cm inside a 5 s episode. ``--init`` is optional
for stage 2; without it the newest stage-1 ``best_model`` under ``runs/`` is used.
"""

from __future__ import annotations

import argparse
import glob
import json
import os
import sys
import time
from datetime import datetime

# Every physics worker wants its own core. Letting OpenMP and Torch fan out
# inside each of the 16 forked processes oversubscribes the machine and measured
# slower than single-threaded.
for _var in ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS"):
    os.environ.setdefault(_var, "1")

import torch  # noqa: E402

torch.set_num_threads(1)

from stable_baselines3 import PPO  # noqa: E402
from stable_baselines3.common.callbacks import CallbackList, CheckpointCallback  # noqa: E402
from stable_baselines3.common.logger import configure  # noqa: E402
from stable_baselines3.common.monitor import Monitor  # noqa: E402
from stable_baselines3.common.vec_env import SubprocVecEnv  # noqa: E402

TRAINING_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, TRAINING_DIR)

from envs.rusty_env import Mode, RewardConfig, make_env  # noqa: E402
from train.callbacks import (  # noqa: E402
    DeadlineCallback,
    EpisodeMetricsCallback,
    EvalAndTrack,
    StageEarlyStopCallback,
)
from train.evaluate import evaluate  # noqa: E402

RUNS_DIR = os.path.join(TRAINING_DIR, "runs")


def make_vec_env(mode: Mode, n_envs: int, seed: int) -> SubprocVecEnv:
    # Monitor supplies info["episode"]["r"], which EpisodeMetricsCallback logs;
    # RustyEnv itself reports only info["stats"].
    return SubprocVecEnv([
        (lambda factory=make_env(mode, seed + i): Monitor(factory()))
        for i in range(n_envs)
    ])


def build_model(stage: int, n_envs: int, seed: int, init: str | None) -> tuple[PPO, SubprocVecEnv]:
    mode = Mode.BALANCE if stage == 1 else Mode.NAVIGATE
    vec = make_vec_env(mode, n_envs, seed)
    if init is not None:
        model = PPO.load(init, env=vec, device="cpu", custom_objects={"learning_rate": 1e-4})
        # The fine-tune keeps the stage-1 weights but trains more gently.
        model.learning_rate = 1e-4
        model._setup_lr_schedule()
        return model, vec
    model = PPO(
        "MlpPolicy",
        vec,
        learning_rate=3e-4,
        n_steps=2048,
        batch_size=512,
        n_epochs=5,
        gamma=0.997,
        gae_lambda=0.95,
        clip_range=0.2,
        ent_coef=0.005,
        vf_coef=0.5,
        max_grad_norm=0.5,
        policy_kwargs={"net_arch": [64, 64], "log_std_init": -1.0},
        seed=seed,
        device="cpu",
        verbose=0,
    )
    return model, vec


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--stage", type=int, required=True, choices=(1, 2))
    ap.add_argument("--minutes", type=float, default=60.0, help="wall-clock budget per run")
    ap.add_argument("--envs", type=int, default=16)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--init", default=None, help="checkpoint to warm-start from")
    ap.add_argument("--run-dir", default=None)
    ap.add_argument("--eval-every", type=int, default=5, help="rollouts between evaluations")
    ap.add_argument("--eval-episodes", type=int, default=20)
    ap.add_argument("--patience", type=int, default=8, help="evaluations without improvement")
    ap.add_argument("--min-minutes", type=float, default=15.0, help="earliest early stop")
    args = ap.parse_args()

    if args.stage == 2 and args.init is None:
        cands = sorted(glob.glob(os.path.join(RUNS_DIR, "stage1_*", "best_model.zip")),
                       key=os.path.getmtime)
        if cands:
            args.init = cands[-1][:-4]
            print(f"warm start from {args.init}")
        else:
            print("stage 2 needs --init or a completed stage-1 run under runs/", file=sys.stderr)
            return 2

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    run_dir = args.run_dir or os.path.join(RUNS_DIR, f"stage{args.stage}_{stamp}")
    os.makedirs(run_dir, exist_ok=True)
    with open(os.path.join(run_dir, "config.json"), "w") as fh:
        cfg = RewardConfig.stage2() if args.stage == 2 else RewardConfig.stage1()
        json.dump({**vars(args), "reward": cfg.as_dict()}, fh, indent=2)

    model, vec = build_model(args.stage, args.envs, args.seed, args.init)
    model.set_logger(configure(os.path.join(run_dir, "tb"), ["stdout", "tensorboard"]))

    evals = EvalAndTrack(args.stage, run_dir, args.eval_every, args.eval_episodes)
    callbacks = CallbackList([
        EpisodeMetricsCallback(),
        evals,
        CheckpointCallback(save_freq=max(1, 2_000_000 // args.envs), save_path=run_dir,
                           name_prefix=f"stage{args.stage}", save_replay_buffer=False,
                           save_vecnormalize=False),
        StageEarlyStopCallback(evals, args.patience, args.min_minutes * 60.0),
        DeadlineCallback(args.minutes * 60.0),
    ])

    started = time.time()
    try:
        model.learn(total_timesteps=10**9, callback=callbacks, progress_bar=False)
    except KeyboardInterrupt:
        print("interrupted")
    model.save(os.path.join(run_dir, "final_model"))
    final = evaluate(model, args.stage, args.eval_episodes)
    with open(os.path.join(run_dir, "final_eval.json"), "w") as fh:
        json.dump(final, fh, indent=2)
    print(f"done in {(time.time() - started) / 60:.1f} min, "
          f"timesteps={model.num_timesteps:,}")
    print(json.dumps(final, indent=2))
    vec.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
