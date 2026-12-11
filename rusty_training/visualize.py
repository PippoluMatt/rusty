"""Watch a trained PPO policy balance (and, in stage 2, drive) rusty in MuJoCo.

    .venv/bin/python rusty_training/visualize.py
    .venv/bin/python rusty_training/visualize.py --model runs/stage2_*/best_model
    .venv/bin/python rusty_training/visualize.py --headless --steps 500

The policy drives the same ``RustyEnv`` used for training, so the observation,
action scaling and physics are exactly those the checkpoint was trained with.
Without ``--model`` the newest ``best_model.zip`` under ``runs/`` is used; the
training stage is read from the run's ``config.json`` (fallback: the directory
name), because stage 2 needs ``Mode.NAVIGATE`` for a correct observation.

Viewer controls: SPACE pause, R reset, D deterministic/stochastic, +/- playback
speed, C cycle camera (tracking/free), left-drag rotate, right-drag pan.
"""

from __future__ import annotations

import argparse
import glob
import json
import math
import os
import sys
import time

import mujoco
import mujoco.viewer
import numpy as np

TRAINING_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, TRAINING_DIR)

from envs.rusty_env import SUCCESS_RADIUS, Mode, RustyEnv  # noqa: E402

RUNS_DIR = os.path.join(TRAINING_DIR, "runs")

# GLFW key codes, used by the passive viewer's key callback.
KEY_SPACE, KEY_R, KEY_D, KEY_C = 32, 82, 68, 67
KEY_EQUAL, KEY_MINUS = 61, 45
SPEEDS = (0.1, 0.25, 0.5, 1.0, 2.0, 4.0)

# Auto-reset is delayed so a fall is visible instead of flashing by.
FALL_HOLD_SECONDS = 1.0
# Overlay text is queued through the viewer's UI thread; 20 Hz is enough.
OVERLAY_PERIOD = 0.05


def load_policy(checkpoint: str):
    """Load a PPO checkpoint and check its observation layout.

    The import is deferred: OpenCV (pulled in transitively by
    stable_baselines3) initialises its own GL/EGL context, and doing that before
    MuJoCo's viewer starts makes the process segfault while the viewer thread
    tears down. Launching the viewer first and importing afterwards exits cleanly.
    """
    from stable_baselines3 import PPO

    model = PPO.load(checkpoint, device="cpu")
    if tuple(model.observation_space.shape) != (32,):
        raise SystemExit(f"checkpoint expects observations "
                         f"{model.observation_space.shape}, this environment "
                         f"provides (32,)")
    return model


def default_checkpoint() -> str:
    candidates = glob.glob(os.path.join(RUNS_DIR, "**", "best_model.zip"), recursive=True)
    if not candidates:
        raise SystemExit(f"no best_model.zip under {RUNS_DIR}; pass --model")
    return max(candidates, key=os.path.getmtime)


def infer_stage(checkpoint: str) -> int:
    """Training stage of a checkpoint, from its run config or directory name."""
    run_dir = os.path.dirname(os.path.abspath(checkpoint))
    config_path = os.path.join(run_dir, "config.json")
    if os.path.isfile(config_path):
        try:
            with open(config_path) as fh:
                stage = int(json.load(fh).get("stage", 0))
            if stage in (1, 2):
                return stage
        except (OSError, ValueError, TypeError):
            pass
    return 2 if "stage2" in os.path.basename(run_dir).lower() else 1


def add_goal_marker(scene: mujoco.MjvScene, goal: np.ndarray) -> None:
    """Disc at the goal centre plus a vertical arrow, drawn as user geoms."""
    geom = scene.geoms[scene.ngeom]
    scene.ngeom += 1
    mujoco.mjv_initGeom(
        geom,
        mujoco.mjtGeom.mjGEOM_CYLINDER,
        np.array([SUCCESS_RADIUS, 0.002, 0.0]),
        np.array([goal[0], goal[1], 0.004]),
        np.eye(3).reshape(9),
        np.array([0.2, 0.9, 0.3, 0.55], dtype=np.float32),
    )
    geom = scene.geoms[scene.ngeom]
    scene.ngeom += 1
    mujoco.mjv_initGeom(
        geom,
        mujoco.mjtGeom.mjGEOM_ARROW,
        np.zeros(3),
        np.zeros(3),
        np.eye(3).reshape(9),
        np.array([0.2, 0.9, 0.3, 0.85], dtype=np.float32),
    )
    mujoco.mjv_connector(
        geom,
        mujoco.mjtGeom.mjGEOM_ARROW,
        0.008,
        np.array([goal[0], goal[1], 0.01]),
        np.array([goal[0], goal[1], 0.30]),
    )


def close_viewer(viewer: mujoco.viewer.Handle, timeout: float = 3.0) -> None:
    """Close the viewer and wait for its render-loop thread to finish.

    glfw destroys the GL context on that thread. Exiting the interpreter while it
    is still doing so segfaults — measured on this machine in roughly one run out
    of eight, and on every run once OpenCV (imported by stable_baselines3) has
    created its own EGL context. Waiting until the viewer's Simulate object is
    actually gone removes the race; there is no public "render loop finished"
    signal, hence the weakref.
    """
    viewer.close()
    sim_ref = getattr(viewer, "_sim", None)
    if sim_ref is None:
        time.sleep(0.2)
        return
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and sim_ref() is not None:
        time.sleep(0.01)


class ViewerControls:
    """Flags written by the viewer thread, read by the simulation loop."""

    def __init__(self, camera_tracking: bool, speed_index: int):
        self.paused = False
        self.reset_requested = False
        self.deterministic = True
        self.camera_tracking = camera_tracking
        self.speed_index = speed_index
        self._needs_camera_update = True
        self._needs_camera_reframe = True

    @property
    def speed(self) -> float:
        return SPEEDS[self.speed_index]

    def on_key(self, key: int) -> None:
        if key == KEY_SPACE:
            self.paused = not self.paused
        elif key == KEY_R:
            self.reset_requested = True
        elif key == KEY_D:
            self.deterministic = not self.deterministic
        elif key == KEY_C:
            self.camera_tracking = not self.camera_tracking
            self._needs_camera_update = True
        elif key in (KEY_EQUAL, KEY_MINUS):
            step = 1 if key == KEY_EQUAL else -1
            self.speed_index = min(max(self.speed_index + step, 0), len(SPEEDS) - 1)

    def new_episode(self) -> None:
        self._needs_camera_reframe = True

    def apply_camera(self, viewer: mujoco.viewer.Handle, env: RustyEnv,
                     goal: np.ndarray) -> None:
        """Keep the robot (and the goal, when navigating) framed.

        The camera stays ``mjCAMERA_FREE`` so the mouse can still orbit and zoom:
        only ``lookat`` follows the robot, and the distance is reframed once per
        episode. ``mjCAMERA_TRACKING`` was rejected because it follows the body
        alone, which puts a goal up to 3 m away off-screen.
        """
        if not self.camera_tracking:
            if self._needs_camera_update:
                self._needs_camera_update = False
                with viewer.lock():
                    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            return

        robot = env.data.qpos[0:2]
        if env.mode is Mode.NAVIGATE:
            midpoint = 0.5 * (robot + goal)
            distance = max(1.6, 1.2 * float(np.linalg.norm(goal - robot)) + 0.9)
        else:
            midpoint = robot
            distance = 1.6

        with viewer.lock():
            viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            if self._needs_camera_update:
                self._needs_camera_update = False
                viewer.cam.elevation = -18.0
                viewer.cam.azimuth = 130.0
            if self._needs_camera_reframe:
                self._needs_camera_reframe = False
                viewer.cam.distance = distance
            viewer.cam.lookat[0] = midpoint[0]
            viewer.cam.lookat[1] = midpoint[1]
            viewer.cam.lookat[2] = 0.12


def run_episodes(
    env: RustyEnv,
    model: PPO,
    stage: int,
    controls: ViewerControls,
    viewer: mujoco.viewer.Handle | None,
    total_steps: int | None,
    seed: int | None,
) -> None:
    # Seed only the first reset: re-seeding every episode makes every episode
    # bit-identical to the first one, which is not what watching a policy means.
    pending_seed = seed

    def reset() -> tuple[np.ndarray, np.ndarray]:
        nonlocal pending_seed
        observations, info = env.reset(seed=pending_seed)
        pending_seed = None
        return observations, info["goal"]

    obs, goal = reset()
    episode, steps = 0, 0
    episode_return, episode_steps = 0.0, 0
    fell = success = False
    hold_until = 0.0
    next_step_at = time.perf_counter()
    next_overlay_at = 0.0
    info: dict = {}

    while True:
        now = time.perf_counter()

        speed = controls.speed
        if viewer is not None:
            if not viewer.is_running():
                break
            controls.apply_camera(viewer, env, goal)

        if controls.paused or now < hold_until:
            if total_steps is not None and steps >= total_steps:
                break
            if viewer is not None:
                if controls.reset_requested:
                    controls.reset_requested = False
                    obs, goal = reset()
                    controls.new_episode()
                    if env.mode is Mode.NAVIGATE:
                        with viewer.lock():
                            viewer.user_scn.ngeom = 0
                            add_goal_marker(viewer.user_scn, goal)
                viewer.sync()
                if now >= next_overlay_at:
                    # Keeps the PAUSED / speed indicator live while frozen.
                    next_overlay_at = now + OVERLAY_PERIOD
                    _set_overlay(viewer, controls, stage, episode, episode_steps,
                                 env, info, episode_return)
            time.sleep(0.01)
            next_step_at = time.perf_counter() + env.dt / speed
            continue

        if controls.reset_requested or hold_until:
            # Held fall/success pose finished or R was pressed: start over.
            controls.reset_requested = False
            hold_until = 0.0
            obs, goal = reset()
            controls.new_episode()
            episode += 1
            episode_return, episode_steps = 0.0, 0
            fell = success = False
            next_step_at = time.perf_counter()

        action, _ = model.predict(obs, deterministic=controls.deterministic)
        obs, reward, terminated, truncated, info = env.step(action)
        episode_return += reward
        episode_steps += 1
        steps += 1
        fell = fell or info["fell"]
        success = success or info["success"]

        if viewer is not None:
            with viewer.lock():
                viewer.user_scn.ngeom = 0
                if env.mode is Mode.NAVIGATE:
                    add_goal_marker(viewer.user_scn, goal)
            viewer.sync()

            if now >= next_overlay_at:
                next_overlay_at = now + OVERLAY_PERIOD
                _set_overlay(viewer, controls, stage, episode, episode_steps,
                             env, info, episode_return)

        if terminated or truncated:
            elapsed = episode_steps * env.dt
            print(
                f"episode {episode}: t={elapsed:.2f}s steps={episode_steps} "
                f"return={episode_return:.2f} "
                f"{'FALL' if fell else ('GOAL' if success else 'end')} "
                f"pitch={math.degrees(info['pitch']):+.1f}deg",
                flush=True,
            )
            hold_until = time.perf_counter() + FALL_HOLD_SECONDS / speed

        if total_steps is not None and steps >= total_steps:
            break

        if viewer is None:
            continue  # headless: keep physics at full speed
        next_step_at += env.dt / speed
        remaining = next_step_at - time.perf_counter()
        if remaining > 0.0:
            time.sleep(remaining)
        else:
            # Falling behind real time (slow render): drop the debt instead of
            # sprinting to catch up, which would make the motion unreadable.
            next_step_at = time.perf_counter()


def _set_overlay(viewer: mujoco.viewer.Handle, controls: ViewerControls, stage: int,
                 episode: int, episode_steps: int, env: RustyEnv, info: dict,
                 episode_return: float) -> None:
    pitch = math.degrees(float(info.get("pitch", 0.0)))
    roll = math.degrees(float(info.get("roll", 0.0)))
    speed = float(info.get("speed", 0.0))
    dist = float(info.get("distance", 0.0))
    torque = env.data.ctrl
    if env.mode is Mode.NAVIGATE:
        motion = f"speed {speed:5.2f} m/s   goal dist {dist:5.2f} m"
    else:
        motion = f"speed {speed:5.2f} m/s   balancing in place"
    lines = [
        f"stage {stage}  {'NAVIGATE' if env.mode is Mode.NAVIGATE else 'BALANCE'}  "
        f"episode {episode}",
        f"t {episode_steps * env.dt:5.2f}s   return {episode_return:8.2f}",
        f"pitch {pitch:+6.1f}deg   roll {roll:+6.1f}deg",
        motion,
        f"torque R {torque[0]:+6.2f} Nm   L {torque[1]:+6.2f} Nm",
        "",
        f"{'PAUSED' if controls.paused else f'x{controls.speed:g}'}  "
        f"{'det' if controls.deterministic else 'stochastic'}",
    ]
    viewer.set_texts([
        (mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT,
         "\n".join(lines), None),
        (mujoco.mjtFontScale.mjFONTSCALE_100, mujoco.mjtGridPos.mjGRID_BOTTOMRIGHT,
         "SPACE pause  R reset  D det/stoch  +/- speed  C camera", None),
    ])


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", default=None, help="checkpoint (.zip) or its path without extension")
    ap.add_argument("--stage", type=int, choices=(1, 2), default=None,
                    help="override the stage inferred from the run directory")
    ap.add_argument("--goal", type=float, nargs=2, metavar=("X", "Y"), default=None,
                    help="fixed goal for stage 2 (default: sampled each episode)")
    ap.add_argument("--speed", type=float, default=1.0, help="initial playback speed multiplier")
    ap.add_argument("--stochastic", action="store_true",
                    help="sample actions instead of using the policy mean")
    ap.add_argument("--free-camera", action="store_true",
                    help="start without the camera following the robot")
    ap.add_argument("--randomize", dest="randomize", action="store_true", default=True,
                    help="randomize the initial pose (default)")
    ap.add_argument("--no-randomize", dest="randomize", action="store_false",
                    help="start every episode from the neutral pose")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--headless", action="store_true",
                    help="run without the viewer, for machines without a display")
    ap.add_argument("--steps", type=int, default=None,
                    help="stop after this many control steps, then exit")
    args = ap.parse_args()

    checkpoint = args.model or default_checkpoint()
    stage = args.stage or infer_stage(checkpoint)
    mode = Mode.BALANCE if stage == 1 else Mode.NAVIGATE
    goal = tuple(args.goal) if args.goal is not None else None

    env = RustyEnv(mode=mode, goal=goal, randomize=args.randomize, seed=args.seed)

    speed_index = min(range(len(SPEEDS)), key=lambda i: abs(SPEEDS[i] - args.speed))
    controls = ViewerControls(camera_tracking=not args.free_camera, speed_index=speed_index)
    controls.deterministic = not args.stochastic

    print(f"checkpoint: {checkpoint}\nstage {stage} ({mode.name}), "
          f"{'deterministic' if controls.deterministic else 'stochastic'} policy",
          flush=True)

    if args.headless:
        run_episodes(env, load_policy(checkpoint), stage, controls, None,
                     args.steps, args.seed)
        env.close()
        return 0

    try:
        viewer = mujoco.viewer.launch_passive(env.model, env.data,
                                              key_callback=controls.on_key)
    except (RuntimeError, mujoco.FatalError) as exc:
        print(f"could not open the MuJoCo viewer ({exc}); use --headless", file=sys.stderr)
        return 1

    try:
        # Imported only now, after the viewer's GL context exists (see
        # load_policy), and inside the try so a bad checkpoint still tears the
        # viewer down.
        model = load_policy(checkpoint)
        run_episodes(env, model, stage, controls, viewer, args.steps, args.seed)
    finally:
        close_viewer(viewer)
        env.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
