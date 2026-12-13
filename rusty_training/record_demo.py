"""Record a stage-2 PPO checkpoint driving through checkpoints, as an MP4.

    .venv/bin/python rusty_training/record_demo.py
    .venv/bin/python rusty_training/record_demo.py --checkpoints "1,0; 2,1" --out /tmp/demo.mp4

Visualization only: `RustyEnv` samples one goal per reset, so this script
re-points the goal at the next checkpoint on success and restarts the episode
step counter, which otherwise ends the run at the 5 s horizon. Physics, action
scaling and observation layout are those the checkpoint was trained with.

The MP4 is piped through ffmpeg (system `ffmpeg`, else `imageio-ffmpeg`), which
is needed for H.264 output only; nothing else in the training stack depends on
it. A palette GIF is written next to the MP4 unless `--no-gif` is passed.
"""

from __future__ import annotations

import argparse
import glob
import json
import os
import shutil
import subprocess
import sys

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

TRAINING_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, TRAINING_DIR)

from envs.rusty_env import SUCCESS_RADIUS, Mode, RustyEnv  # noqa: E402
from visualize import infer_stage, load_policy  # noqa: E402

RUNS_DIR = os.path.join(TRAINING_DIR, "runs")
# Reached checkpoints, seed 0, 4/4 with the delivered policy (fall threshold 30°).
DEFAULT_CHECKPOINTS = [(1.26, 0.07), (2.0, 0.7), (2.293, 1.6), (2.236, 2.455)]
FONT_BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
FONT_REGULAR = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"


def default_checkpoint() -> str:
    """The policy a run recorded as delivered, else its newest stage-2 best model.

    `best_model.zip` is selected by the stage score, which favours success rate;
    the delivery record names the checkpoint chosen by the wider sweep. For the
    retained runs those differ, and the delivered one holds the demo route.
    """
    for delivered in glob.glob(os.path.join(RUNS_DIR, "stage2_*", "delivered.json")):
        try:
            with open(delivered) as fh:
                policy = json.load(fh).get("policy")
        except (OSError, ValueError):
            continue
        if policy:
            repo_root = os.path.dirname(TRAINING_DIR)
            return policy if os.path.isabs(policy) else os.path.join(repo_root, policy)
    candidates = glob.glob(os.path.join(RUNS_DIR, "stage2_*", "best_model.zip"))
    if not candidates:
        raise SystemExit(f"no stage-2 best_model.zip under {RUNS_DIR}; pass --model")
    return max(candidates, key=os.path.getmtime)


def ffmpeg_exe() -> str:
    exe = shutil.which("ffmpeg")
    if exe:
        return exe
    try:
        import imageio_ffmpeg
    except ImportError:
        raise SystemExit("ffmpeg not found: install ffmpeg, or pip install imageio-ffmpeg")
    return imageio_ffmpeg.get_ffmpeg_exe()


def parse_checkpoints(text: str) -> list[tuple[float, float]]:
    points = []
    for pair in text.split(";"):
        x, y = (float(v) for v in pair.replace(",", " ").split())
        points.append((x, y))
    if not points:
        raise SystemExit("--checkpoints needs at least one x,y pair")
    return points


def load_font(path: str, size: int) -> ImageFont.FreeTypeFont:
    try:
        return ImageFont.truetype(path, size)
    except OSError:
        return ImageFont.load_default(size)


def draw_checkpoint(scene: mujoco.MjvScene, xy: np.ndarray, index: int,
                    reached: int) -> None:
    """Disc at the checkpoint centre; the active one also gets a beam."""
    active = index == reached
    if index < reached:
        color, radius, alpha = (0.15, 0.65, 0.25), 0.09, 0.55
    elif active:
        color, radius, alpha = (0.20, 1.0, 0.35), SUCCESS_RADIUS, 0.75
    else:
        color, radius, alpha = (0.75, 0.8, 0.85), 0.07, 0.30

    geom = scene.geoms[scene.ngeom]
    scene.ngeom += 1
    mujoco.mjv_initGeom(
        geom,
        mujoco.mjtGeom.mjGEOM_CYLINDER,
        np.array([radius, 0.002, 0.0]),
        np.array([xy[0], xy[1], 0.004]),
        np.eye(3).reshape(9),
        np.array([*color, alpha], dtype=np.float32),
    )
    if not active:
        return
    geom = scene.geoms[scene.ngeom]
    scene.ngeom += 1
    mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_ARROW, np.zeros(3), np.zeros(3),
                        np.eye(3).reshape(9), np.array([*color, 0.35], dtype=np.float32))
    mujoco.mjv_connector(
        geom, mujoco.mjtGeom.mjGEOM_ARROW, 0.012,
        np.array([xy[0], xy[1], 0.01]), np.array([xy[0], xy[1], 0.45]),
    )


def draw_hud(frame: np.ndarray, *, speed: float, distance: float, sim_time: float,
             reached: int, total: int, playback: float, done: bool) -> np.ndarray:
    """Overlay with the run identity, the checkpoint progress and live telemetry."""
    height, width = frame.shape[:2]
    # Laid out for 1280x720 and scaled from there, so --width/--height stay usable.
    k = width / 1280.0

    def px(value: float) -> int:
        return int(round(value * k))

    image = Image.fromarray(frame).convert("RGBA")
    layer = Image.new("RGBA", image.size, (0, 0, 0, 0))
    draw = ImageDraw.Draw(layer)
    bold_big = load_font(FONT_BOLD, px(34))
    bold = load_font(FONT_BOLD, px(26))
    regular = load_font(FONT_REGULAR, px(22))
    small = load_font(FONT_REGULAR, px(18))
    margin = px(24)

    draw.rounded_rectangle((margin, margin, margin + px(640), margin + px(92)),
                           px(10), fill=(12, 14, 16, 190))
    draw.text((margin + px(20), margin + px(10)),
              "RUSTY  ·  robot auto-bilanciante a due ruote",
              font=bold, fill=(240, 244, 248, 255))
    draw.text((margin + px(20), margin + px(52)),
              "Navigazione autonoma con PPO  ·  simulazione MuJoCo",
              font=small, fill=(168, 178, 188, 255))

    top = height - margin - px(132)
    draw.rounded_rectangle((margin, top, margin + px(430), top + px(132)),
                           px(10), fill=(12, 14, 16, 190))
    draw.text((margin + px(20), top + px(10)), f"CHECKPOINT {min(reached + 1, total)}/{total}",
              font=bold, fill=(120, 240, 150, 255) if not done else (240, 244, 248, 255))
    draw.text((margin + px(20), top + px(46)), f"velocità   {speed:4.2f} m/s",
              font=regular, fill=(226, 232, 238, 255))
    draw.text((margin + px(20), top + px(72)), f"distanza   {distance:4.2f} m",
              font=regular, fill=(226, 232, 238, 255))
    for index in range(total):
        x = margin + px(250) + index * px(34)
        fill = (60, 220, 110, 255) if index < reached else (90, 100, 110, 255)
        draw.ellipse((x, top + px(52), x + px(20), top + px(72)), fill=fill)

    label = f"t {sim_time:5.2f} s  ·  moviola x{playback:g}"
    box = draw.textbbox((0, 0), label, font=small)
    draw.rounded_rectangle((width - margin - (box[2] + px(28)), height - margin - px(44),
                            width - margin, height - margin), px(10),
                           fill=(12, 14, 16, 180))
    draw.text((width - margin - (box[2] + px(14)), height - margin - px(36)), label,
              font=small, fill=(190, 198, 206, 255))

    if done:
        text = f"MISSIONE COMPLETATA  ·  {total}/{total} CHECKPOINT"
        box = draw.textbbox((0, 0), text, font=bold_big)
        w, h = box[2] - box[0], box[3] - box[1]
        x, y = (width - w) // 2, (height - h) // 2 + px(40)
        draw.rounded_rectangle((x - px(26), y - px(14), x + w + px(26), y + h + px(22)),
                               px(14), fill=(12, 14, 16, 205))
        draw.text((x, y - px(4)), text, font=bold_big, fill=(120, 240, 150, 255))

    return np.asarray(Image.alpha_composite(image, layer).convert("RGB"))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", default=None, help="stage-2 checkpoint (.zip)")
    ap.add_argument("--checkpoints", default=None,
                    help='sequence as "x,y; x,y; ..." (default: the published route)')
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--speed", type=float, default=0.5, help="playback multiplier")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--hold", type=float, default=1.0,
                    help="seconds of video after the last checkpoint")
    ap.add_argument("--out", default=os.path.join(TRAINING_DIR, os.pardir,
                                                  "docs", "media",
                                                  "rusty_checkpoints.mp4"))
    ap.add_argument("--gif", action="store_true", default=True,
                    help="also write a palette GIF next to the MP4 (default)")
    ap.add_argument("--no-gif", dest="gif", action="store_false")
    ap.add_argument("--gif-width", type=int, default=520)
    ap.add_argument("--gif-fps", type=float, default=10.0)
    args = ap.parse_args()

    checkpoint = args.model or default_checkpoint()
    if infer_stage(checkpoint) != 2:
        raise SystemExit(f"{checkpoint} is not a stage-2 (navigation) checkpoint")
    points = parse_checkpoints(args.checkpoints) if args.checkpoints else DEFAULT_CHECKPOINTS
    width, height = args.width, args.height

    env = RustyEnv(mode=Mode.NAVIGATE, goal=points[0], randomize=False, seed=args.seed)
    # Presentation-only scene tweaks, applied in memory: the shipped scene has
    # a 4 m floor whose edge shows in the background, and its key light leaves
    # the far half of the ground dark.
    env.model.geom_size[env.model.geom("floor").id] = [20.0, 20.0, 0.1]
    env.model.mat_texrepeat[env.model.material("grid").id] = [16.0, 16.0]
    env.model.vis.headlight.ambient[:] = [0.45, 0.45, 0.45]
    env.model.vis.headlight.diffuse[:] = [0.5, 0.5, 0.5]
    env.model.vis.global_.offwidth = max(env.model.vis.global_.offwidth, width)
    env.model.vis.global_.offheight = max(env.model.vis.global_.offheight, height)
    env.model.vis.global_.fovy = 55.0
    renderer = mujoco.Renderer(env.model, height, width)
    model = load_policy(checkpoint)

    cam = mujoco.MjvCamera()
    cam.elevation, cam.azimuth = -20.0, 148.0
    lookat = np.array([0.0, 0.0, 0.16])
    distance = 1.5

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    ffmpeg = subprocess.Popen(
        [ffmpeg_exe(), "-y", "-loglevel", "error",
         "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{width}x{height}",
         "-r", str(args.fps), "-i", "-",
         "-c:v", "libx264", "-preset", "slow", "-crf", "20",
         "-pix_fmt", "yuv420p", "-movflags", "+faststart", args.out],
        stdin=subprocess.PIPE,
    )

    obs, _ = env.reset(seed=args.seed)
    goal = np.array(points[0], dtype=np.float64)
    reached = 0
    sim_time = 0.0
    next_frame = 0.0
    frame_period = args.speed / args.fps
    frames = 0
    last_frame = None

    try:
        while True:
            action, _ = model.predict(obs, deterministic=True)
            obs, _, _, _, info = env.step(action)
            sim_time += env.dt
            if info["fell"]:
                raise SystemExit(f"policy fell at t={sim_time:.2f}s after "
                                 f"{reached}/{len(points)} checkpoints; try --seed")

            if info["success"]:
                reached += 1
                if reached < len(points):
                    goal = np.array(points[reached], dtype=np.float64)
                    env.set_goal(goal)

            if sim_time < next_frame:
                continue
            next_frame = sim_time + frame_period
            frames += 1

            robot = env.data.qpos[0:2]
            # Frame the robot and the active checkpoint: aim a little ahead of
            # the robot and pull back with the separation, so the robot stays
            # large on screen while the goal marker stays in view.
            aim = robot + 0.42 * (goal - robot) if reached < len(points) else robot
            lookat += 0.3 * (np.array([aim[0], aim[1], 0.16]) - lookat)
            separation = float(np.linalg.norm(goal - robot))
            target = 1.5 + 0.3 * min(separation, 3.0) if reached < len(points) else 1.5
            distance += 0.18 * (target - distance)
            cam.lookat[:] = lookat
            cam.distance = distance

            renderer.update_scene(env.data, camera=cam)
            for index, xy in enumerate(points):
                draw_checkpoint(renderer.scene, np.array(xy), index, reached)
            frame = renderer.render()
            frame = draw_hud(frame, speed=info["speed"], distance=info["distance"],
                             sim_time=sim_time, reached=reached, total=len(points),
                             playback=args.speed, done=reached == len(points))
            last_frame = np.ascontiguousarray(frame)
            ffmpeg.stdin.write(last_frame.tobytes())

            if reached == len(points):
                # Freeze the arrival pose: further physics would let the policy
                # drive on (and eventually fall) after the run is over.
                for _ in range(int(round(args.hold * args.fps))):
                    ffmpeg.stdin.write(last_frame.tobytes())
                frames += int(round(args.hold * args.fps))
                break
    finally:
        ffmpeg.stdin.close()
        ffmpeg.wait()
        renderer.close()
        env.close()

    print(f"{reached}/{len(points)} checkpoints, {frames} frames "
          f"({frames / args.fps:.1f} s at {args.fps} fps) -> {args.out}")

    if args.gif:
        gif_path = os.path.splitext(args.out)[0] + ".gif"
        subprocess.run(
             [ffmpeg_exe(), "-y", "-loglevel", "error", "-i", args.out,
             "-vf", f"fps={args.gif_fps},scale={args.gif_width}:-1:flags=lanczos,"
                    f"split[a][b];[a]palettegen=stats_mode=diff:max_colors=128[p];"
                    f"[b][p]paletteuse=dither=bayer:bayer_scale=3:diff_mode=rectangle",
             gif_path],
            check=True,
        )
        print(f"GIF -> {gif_path} ({os.path.getsize(gif_path) / 1e6:.1f} MB)")
    return 0 if reached == len(points) else 1


if __name__ == "__main__":
    raise SystemExit(main())
