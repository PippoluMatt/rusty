"""Deterministic evaluation shared by training and the CLI.

Metrics are defined once, here, so training logs, early stopping and the final
report all agree:

* ``pitch_rms_deg`` is the RMS of pitch over every step of every evaluated
  episode.
* ``pitch_in_band`` is the fraction of steps whose |pitch| stays inside the
  30 deg band the task specifies. RMS alone hides a policy that is smooth on
  average but occasionally far outside the band.
* ``falls_per_1000_steps`` is ``episodes_that_fell / total_steps * 1000``.
* A fall is a chassis-ground contact (or a numerical blow-up), which is also the
  episode termination.

Two costs dominate evaluation and both are fixed here. Parsing the MuJoCo model
takes ~0.4 s for its 347k mesh vertices, so the evaluation environment is built
once and kept. Feeding one observation at a time to ``model.predict`` cost more
than the physics, so all episodes run in parallel on a vectorized environment.
"""

from __future__ import annotations

import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import SubprocVecEnv

from envs.rusty_env import Mode, make_env


class Evaluator:
    """Deterministic evaluation with one episode per worker, run in lockstep."""

    def __init__(self, stage: int, episodes: int = 20, seed: int = 12345):
        self.stage = stage
        self.episodes = episodes
        self.seed = seed
        mode = Mode.BALANCE if stage == 1 else Mode.NAVIGATE
        self.vec = SubprocVecEnv(
            [make_env(mode, seed + i, randomize=False) for i in range(episodes)],
            start_method="fork",
        )
        # The horizon is derived from the loaded timestep, so ask the workers.
        self.max_steps = int(self.vec.get_attr("episode_steps")[0])
        self._last_result: dict | None = None

    def run(self, model: PPO) -> dict:
        obs = self.vec.reset()
        pitch_sq = np.zeros(self.episodes)
        out_of_band = 0
        band = np.radians(30.0)
        steps = np.zeros(self.episodes, dtype=np.int64)
        returns = np.zeros(self.episodes)
        falls = np.zeros(self.episodes, dtype=bool)
        success = np.zeros(self.episodes, dtype=bool)
        times = np.full(self.episodes, np.nan)
        finished = np.zeros(self.episodes, dtype=bool)

        # Every episode is at most ``max_steps`` long, so the loop is bounded.
        for _ in range(self.max_steps):
            actions, _ = model.predict(obs, deterministic=True)
            obs, rewards, dones, infos = self.vec.step(actions)
            returns += rewards
            for i, info in enumerate(infos):
                if finished[i]:
                    continue
                pitch_sq[i] += float(info["pitch"]) ** 2
                steps[i] += 1
                if abs(float(info["pitch"])) > band:
                    out_of_band += 1
                if info["fell"]:
                    falls[i] = True
                if info["success"]:
                    success[i] = True
                    if np.isnan(times[i]):
                        times[i] = float(info["stats"].time_to_goal or 0.0)
                if dones[i]:
                    finished[i] = True
            if finished.all():
                break

        total_steps = int(steps.sum())
        pitch_rms = float(np.degrees(np.sqrt(pitch_sq.sum() / max(total_steps, 1))))
        return {
            "eval_return": float(returns.mean()),
            "eval_length": float(steps.mean()),
            "pitch_rms_deg": pitch_rms,
            "pitch_in_band": 1.0 - out_of_band / max(total_steps, 1),
            "falls_per_1000_steps": float(falls.sum() / max(total_steps, 1) * 1000.0),
            "success_rate": float(success.mean()),
            "mean_time_to_goal": float(np.nanmean(times)) if np.isfinite(times).any() else None,
            "episodes": self.episodes,
        }

    def close(self) -> None:
        self.vec.close()


def evaluate(model: PPO, stage: int, episodes: int = 20, seed: int = 12345) -> dict:
    """One-shot evaluation, for the CLI and scripts. Training uses ``Evaluator``."""
    ev = Evaluator(stage, episodes, seed)
    try:
        return ev.run(model)
    finally:
        ev.close()


def stage_score(stage: int, metrics: dict) -> float:
    """Single number the early-stop callback watches. Higher is better."""
    if stage == 1:
        # Survival dominates. Pitch RMS breaks ties between full-length
        # episodes, and is weighted so a 1 deg change moves the score by 1: with
        # a 0.01 weight the term was smaller than the pitch noise of a stochastic
        # policy and early stopping could never fire.
        return metrics["eval_length"] - metrics["pitch_rms_deg"]
    # Success dominates; among equally successful policies prefer the one that
    # keeps the pitch band tighter, which is the difference between driving and
    # leaning into the fall limit.
    return (metrics["success_rate"] * 100.0
            - metrics["falls_per_1000_steps"]
            - 0.05 * metrics["pitch_rms_deg"])
