"""Callbacks shared by both training stages.

A run is bounded by wall clock, not by a step count: the budget is one hour per
stage, and physics throughput depends on machine load. The deadline and
early-stop callbacks therefore watch timers and evaluation history rather than
``num_timesteps``.
"""

from __future__ import annotations

import json
import os
import time

import numpy as np
from stable_baselines3.common.callbacks import BaseCallback

from train.evaluate import Evaluator, stage_score


class EvalAndTrack(BaseCallback):
    """Evaluate deterministically every N rollouts and keep the best checkpoint."""

    def __init__(self, stage: int, run_dir: str, eval_freq_rollouts: int = 5, episodes: int = 20):
        super().__init__()
        self.stage = stage
        self.run_dir = run_dir
        self.eval_freq_rollouts = max(1, eval_freq_rollouts)
        self.episodes = episodes
        self.history: list[dict] = []
        self.best_score = -np.inf
        self._last_rollout = -1
        self._evaluator: Evaluator | None = None

    def _on_training_start(self) -> None:
        # One environment, reused for every evaluation: parsing the MuJoCo model
        # takes ~0.4 s because of its 347k mesh vertices.
        self._evaluator = Evaluator(self.stage, self.episodes)

    def _on_step(self) -> bool:
        # `num_timesteps` counts every environment, so one rollout is
        # n_steps * n_envs. Dividing by n_steps alone made this fire 16x too
        # often with 16 workers and cost two thirds of the throughput.
        n_envs = getattr(self.training_env, "num_envs", 1)
        rollouts = self.num_timesteps // (self.model.n_steps * n_envs)
        if rollouts == 0 or rollouts % self.eval_freq_rollouts != 0 or rollouts == self._last_rollout:
            return True
        self._last_rollout = rollouts

        assert self._evaluator is not None
        metrics = self._evaluator.run(self.model)
        metrics["timesteps"] = self.num_timesteps
        self.history.append(metrics)
        for key, value in metrics.items():
            if isinstance(value, float):
                self.logger.record(f"eval/{key}", value)

        score = stage_score(self.stage, metrics)
        if score > self.best_score + 1e-9:
            self.best_score = score
            self.model.save(os.path.join(self.run_dir, "best_model"))
        with open(os.path.join(self.run_dir, "eval_history.json"), "w") as fh:
            json.dump(self.history, fh, indent=2)
        fields = " ".join(f"{k}={v:.3f}" for k, v in metrics.items()
                          if isinstance(v, float))
        print(f"[eval] rollout {rollouts} score={score:.4f} {fields}", flush=True)
        return True


class DeadlineCallback(BaseCallback):
    """Stop training once the wall-clock budget is spent."""

    def __init__(self, seconds: float):
        super().__init__()
        self.seconds = seconds
        self.started = time.time()

    def _on_step(self) -> bool:
        if time.time() - self.started >= self.seconds:
            print(f"[deadline] {self.seconds / 60:.0f} min elapsed, stopping", flush=True)
            return False
        return True


class StageEarlyStopCallback(BaseCallback):
    """Stop when the evaluation score has not improved for ``patience`` evaluations.

    Never fires before ``min_seconds``, so a slow warm-up is not read as a
    plateau.
    """

    def __init__(self, patience: int, min_seconds: float):
        super().__init__()
        self.patience = patience
        self.min_seconds = min_seconds
        self.started = time.time()
        self._best = -np.inf
        self._since = 0

    def _on_step(self) -> bool:
        if time.time() - self.started < self.min_seconds:
            return True
        tracker = _find_tracker(self.model)
        if tracker is None or not tracker.history:
            return True
        score = stage_score(tracker.stage, tracker.history[-1])
        # Evaluation is deterministic, but the stochastic policy is not: pitch RMS
        # alone moves the stage-1 score by a few hundredths. A threshold below
        # that noise would read every lucky evaluation as progress.
        if score > self._best + 0.1:
            self._best = score
            self._since = 0
        else:
            self._since += 1
        if self._since >= self.patience:
            print(f"[early-stop] no improvement for {self.patience} evaluations "
                  f"(best score={self._best:.4f})", flush=True)
            return False
        return True


class EpisodeMetricsCallback(BaseCallback):
    """Log the mean return of the last 100 episodes."""

    def __init__(self):
        super().__init__()
        self._returns: list[float] = []

    def _on_step(self) -> bool:
        for info in self.locals.get("infos", []):
            if "episode" in info:
                self._returns.append(float(info["episode"]["r"]))
        if len(self._returns) > 100:
            self._returns = self._returns[-100:]
        if self._returns:
            self.logger.record("rollout/ep_return_mean_100", float(np.mean(self._returns)))
        return True


def _find_tracker(model) -> EvalAndTrack | None:
    """Locate the evaluation callback inside SB3's CallbackList."""
    chain = getattr(model, "callback", None)
    callbacks = getattr(chain, "callbacks", None) or []
    for cb in callbacks:
        if isinstance(cb, EvalAndTrack):
            return cb
    return None
