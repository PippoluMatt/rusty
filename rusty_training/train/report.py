"""Render a results report from a training run directory.

Reads ``config.json``, ``eval_history.json`` and ``final_eval.json`` from one or
more run directories and writes a Markdown table plus the best/worst evaluation.

    python train/report.py runs/stage1_* runs/stage2_* > results/report.md
"""

from __future__ import annotations

import json
import os
import sys


def read(path: str) -> dict | None:
    try:
        with open(path) as fh:
            return json.load(fh)
    except FileNotFoundError:
        return None


def summarise(run_dir: str) -> dict:
    cfg = read(os.path.join(run_dir, "config.json")) or {}
    history = read(os.path.join(run_dir, "eval_history.json")) or []
    final = read(os.path.join(run_dir, "final_eval.json")) or {}
    delivered = read(os.path.join(run_dir, "delivered.json"))
    best = None
    if history:
        if cfg.get("stage") == 1:
            # Every converged evaluation survives all 1250 steps, so length ties
            # constantly; the tie-break is the one that stays flattest.
            best = min(history, key=lambda e: (-e["eval_length"], e["pitch_rms_deg"]))
        else:
            best = min(history, key=lambda e: (-e["success_rate"],
                                               e["falls_per_1000_steps"],
                                               e["pitch_rms_deg"]))
    return {"dir": run_dir, "config": cfg, "history": history, "final": final,
            "delivered": delivered, "best": best}


def main(argv: list[str]) -> int:
    if not argv:
        print(__doc__, file=sys.stderr)
        return 2
    print("# rusty PPO training results\n")
    for run_dir in argv:
        s = summarise(run_dir)
        cfg, final, best = s["config"], s["final"], s["best"]
        stage = cfg.get("stage", "?")
        print(f"## Stage {stage} — `{os.path.basename(run_dir)}`\n")
        delivered = s["delivered"]
        if delivered:
            print(f"* Delivered policy: `{os.path.basename(delivered['policy'])}`")
        if cfg:
            print(f"* Budget: {cfg.get('minutes')} min, {cfg.get('envs')} environments, seed {cfg.get('seed')}")
            print(f"* Warm start: `{cfg.get('init') or 'none'}`")
            print(f"* Reward: `{cfg.get('reward')}`")
        if delivered and delivered.get("eval_100_episodes"):
            print("\nDelivered policy, 100 deterministic episodes:\n")
            print("| Metric | Value |")
            print("| --- | --- |")
            for key, value in delivered["eval_100_episodes"].items():
                print(f"| `{key}` | {value} |")
        if final:
            episodes = final.get("episodes", "?")
            noun = "episode" if episodes == 1 else "episodes"
            print(f"\nFinal deterministic evaluation ({episodes} {noun}, fixed seeds):\n")
            print("| Metric | Value |")
            print("| --- | --- |")
            for key in ("eval_length", "success_rate", "mean_time_to_goal",
                        "pitch_rms_deg", "falls_per_1000_steps"):
                if key in final:
                    value = final[key]
                    print(f"| `{key}` | {value:.3f} |" if isinstance(value, float) else f"| `{key}` | {value} |")
        if best:
            print(f"\nBest evaluation at {best['timesteps']:,} timesteps: "
                  f"success {best.get('success_rate', 0):.2f}, "
                  f"pitch RMS {best.get('pitch_rms_deg', 0):.2f} deg, "
                  f"falls/1000 steps {best.get('falls_per_1000_steps', 0):.2f}.\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
