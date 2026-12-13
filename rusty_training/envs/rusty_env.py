"""Gymnasium environment for the rusty two-wheeled balancing robot.

The MuJoCo model is used exactly as shipped in `src/rusty_mujoco`: the robot has
two torque motors on the wheel hinges and the sensors declared in
`models/sensors.xml` (IMU orientation, gyro, accelerometer and per-wheel joint
position, velocity and applied torque). The environment adds only quantities
that the sensors do not expose and the task needs: body-frame velocity and the
goal vector. Both are simulation-only "privileged" observations.

Two reward modes share one observation and action layout, so a policy trained
by `Mode.BALANCE` can be fine-tuned by `Mode.NAVIGATE` with `PPO.load`.
"""

from __future__ import annotations

import math
import os
from dataclasses import dataclass, field
from enum import IntEnum

import gymnasium as gym
import mujoco
import numpy as np
from gymnasium import spaces

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SCENE_PATH = os.path.join(REPO_ROOT, "src", "rusty_mujoco", "scenes", "flat_ground.xml")

# Physics is 0.002 s. Two physics steps per control step => 250 Hz, which is the
# lowest rate at which a hand-written pitch PD still recovered from a 10 deg
# tilt in the model measurements (50 Hz and 62 Hz both fell).
CONTROL_DECIMATION = 2

EPISODE_SECONDS = 5.0


def episode_steps(timestep: float, decimation: int = CONTROL_DECIMATION) -> int:
    """Control steps that make up one episode at ``timestep``."""
    return max(1, int(round(EPISODE_SECONDS / (timestep * decimation))))


TORQUE_SCALE = 25.0  # Nm. Measured need: 0.65 Nm at 30 deg pitch, 30 Nm for 3.3 m/s.

# The generated MJCF gives both wheel hinges zero damping and zero armature
# because the URDF that produced it has neither. Without rotor inertia a high
# torque command drives the hinge to thousands of rad/s in one control step and
# MuJoCo's solver diverges (measured: |qvel| > 3000 rad/s, value loss 1e21). Real
# gearmotors do have rotor inertia; these values are applied to the loaded model
# at run time and are not written back to the generated files.
WHEEL_ARMATURE = 0.01  # kg m^2
WHEEL_DAMPING = 0.05  # Nm s/rad
MAX_WHEEL_SPEED = 200.0  # rad/s, 2.5x the 80 rad/s that 4 m/s needs
MAX_SPEED = 4.0  # m/s, the user's target top speed.
SUCCESS_RADIUS = 0.10  # m.
# Chassis-ground contact is the requested fall definition, but by measurement the
# chassis stays 18-23 mm off the floor up to 80 deg of pitch and only touches
# near 90 deg, so contact alone cannot bound the pose. Without a pitch limit a
# policy learns to lean 35 deg to accelerate: it travels faster and the 0.05
# upright penalty does not pay for it. Termination at 30 deg restores the band
# the task was specified with, and it is a fall, not a truncation.
FALL_PITCH = math.radians(30.0)
GOAL_RADIUS_MIN = 0.5
GOAL_RADIUS_MAX = 3.0
WORLD_LIMIT = 20.0  # m; the floor is collision-infinite, this just bounds runaways.

OBS_DIM = 32


class Mode(IntEnum):
    BALANCE = 1
    NAVIGATE = 2


@dataclass
class RewardConfig:
    """Reward weights. Kept in one place so a run records what it trained on.

    Stage 1 and stage 2 use different weights on purpose. In stage 1, standing
    still is the goal, so a per-step alive reward is correct. Carrying that same
    reward into stage 2 inverts the objective: 1250 steps of standing still is
    worth 1750, while reaching a 3 m goal in 500 steps earns 90 for progress and
    50 for success on top of only 700 alive reward. The policy then correctly
    learns to stand still, which is why ``stage2()`` cuts the per-step terms and
    makes success dominate.
    """

    alive: float = 0.8
    upright: float = 0.6
    pitch_out_of_band: float = 1.0  # per radian beyond 30 deg
    pitch_rate: float = 0.02
    linear_velocity: float = 0.05
    yaw_rate: float = 0.02
    torque: float = 0.002
    action_delta: float = 0.01
    time_step: float = 0.0  # per-step cost; makes fast arrival worth more
    progress: float = 30.0  # per metre of progress toward the goal (stage 2)
    success: float = 50.0
    fall: float = 10.0
    overspeed: float = 0.1

    def as_dict(self) -> dict[str, float]:
        return {k: float(v) for k, v in self.__dict__.items()}

    @classmethod
    def stage1(cls) -> "RewardConfig":
        """Survive in place: per-step survival dominates."""
        return cls()

    @classmethod
    def stage2(cls) -> "RewardConfig":
        """Reach the goal: progress and success dominate, survival is only a floor."""
        return cls(
            alive=0.0,
            upright=0.05,
            time_step=0.1,
            pitch_out_of_band=1.0,
            pitch_rate=0.02,
            linear_velocity=0.02,
            yaw_rate=0.02,
            torque=0.001,
            action_delta=0.005,
            progress=60.0,
            success=200.0,
            fall=20.0,
            overspeed=0.5,
        )


@dataclass
class EpisodeStats:
    """Per-episode bookkeeping used by the evaluation harness."""

    return_: float = 0.0
    steps: int = 0
    pitch_sq_sum: float = 0.0
    fell: bool = False
    success: bool = False
    time_to_goal: float | None = None


class RustyEnv(gym.Env):
    """Balance and waypoint navigation for rusty in MuJoCo.

    Parameters
    ----------
    mode:
        ``Mode.BALANCE`` rewards staying upright in place; ``Mode.NAVIGATE``
        adds goal progress and success. The observation layout is identical.
    goal:
        Fixed goal as ``(x, y)`` in world frame. ``None`` samples a goal from a
        uniform disc around the spawn point at every reset.
    randomize:
        Randomize the initial pose. Disable for deterministic evaluation.
    """

    metadata = {"render_modes": ["human"], "render_fps": 250}

    def __init__(
        self,
        mode: Mode = Mode.BALANCE,
        goal: tuple[float, float] | None = None,
        randomize: bool = True,
        reward: RewardConfig | None = None,
        render_mode: str | None = None,
        seed: int | None = None,
    ) -> None:
        super().__init__()
        self.mode = Mode(mode)
        self.fixed_goal = None if goal is None else np.asarray(goal, dtype=np.float64)
        self.randomize = randomize
        self.reward_cfg = reward or (
            RewardConfig.stage2() if self.mode is Mode.NAVIGATE else RewardConfig.stage1()
        )
        self.render_mode = render_mode

        self.model = mujoco.MjModel.from_xml_path(SCENE_PATH)
        self.data = mujoco.MjData(self.model)
        self.decimation = CONTROL_DECIMATION
        self.dt = self.model.opt.timestep * self.decimation
        self.episode_steps = episode_steps(self.model.opt.timestep, self.decimation)

        self._base_geom = self.model.geom("base_link_geom").id
        self._floor_geom = self.model.geom("floor").id
        self._spawn_z = float(self.model.qpos0[2])

        self._wheel_dofs = np.array([
            self.model.joint("right_wheel_joint").dofadr[0],
            self.model.joint("left_wheel_joint").dofadr[0],
        ], dtype=np.int32)
        self.model.dof_armature[self._wheel_dofs] = WHEEL_ARMATURE
        self.model.dof_damping[self._wheel_dofs] = WHEEL_DAMPING

        # Sensor addresses are resolved once; `data.sensor(...)` allocates a view
        # per call and this runs at 250 Hz.
        s = {self.model.sensor(i).name: i for i in range(self.model.nsensor)}
        self._adr_quat = int(np.atleast_1d(self.model.sensor_adr[s["imu_link_orientation"]])[0])
        self._adr_gyro = int(np.atleast_1d(self.model.sensor_adr[s["imu_link_angular_velocity"]])[0])
        self._adr_accel = int(np.atleast_1d(self.model.sensor_adr[s["imu_link_linear_acceleration"]])[0])
        self._adr_rpos = int(np.atleast_1d(self.model.sensor_adr[s["right_wheel_joint_position"]])[0])
        self._adr_rvel = int(np.atleast_1d(self.model.sensor_adr[s["right_wheel_joint_velocity"]])[0])
        self._adr_lpos = int(np.atleast_1d(self.model.sensor_adr[s["left_wheel_joint_position"]])[0])
        self._adr_lvel = int(np.atleast_1d(self.model.sensor_adr[s["left_wheel_joint_velocity"]])[0])

        self.action_space = spaces.Box(-1.0, 1.0, shape=(2,), dtype=np.float32)
        self.observation_space = spaces.Box(-np.inf, np.inf, shape=(OBS_DIM,), dtype=np.float32)

        self._obs = np.zeros(OBS_DIM, dtype=np.float32)
        self._rot = np.zeros(9, dtype=np.float64)
        self._quat = np.zeros(4, dtype=np.float64)
        self._goal = np.zeros(2, dtype=np.float64)
        self._prev_action = np.zeros(2, dtype=np.float64)
        self._prev_dist = 0.0
        self._steps = 0
        self._stats = EpisodeStats()
        self._viewer = None

        self._np_random_seed = seed
        if seed is not None:
            self.reset(seed=seed)

    # ------------------------------------------------------------------ helpers
    def _rotation(self) -> np.ndarray:
        mujoco.mju_quat2Mat(self._rot, self.data.sensordata[self._adr_quat : self._adr_quat + 4])
        return self._rot.reshape(3, 3)

    def _euler(self) -> tuple[float, float, float]:
        r = self._rotation()
        pitch = math.atan2(-r[2, 0], r[2, 2])
        roll = math.atan2(r[2, 1], r[2, 2])
        yaw = math.atan2(r[1, 0], r[0, 0])
        return pitch, roll, yaw

    def _body_velocity(self) -> np.ndarray:
        r = self._rotation()
        return r.T @ self.data.qvel[0:3]

    def _goal_vector(self) -> np.ndarray:
        r = self._rotation()
        delta = self._goal - self.data.qpos[0:2]
        return r[:2, :2].T @ delta

    def _fallen(self) -> bool:
        n = self.data.ncon
        if n == 0:
            return False
        g1 = self.data.contact.geom1[:n]
        g2 = self.data.contact.geom2[:n]
        return bool(((g1 == self._base_geom) & (g2 == self._floor_geom)).any() or
                    ((g2 == self._base_geom) & (g1 == self._floor_geom)).any())

    def _build_obs(self) -> np.ndarray:
        sd = self.data.sensordata
        r = self._rotation()
        pitch, roll, _ = self._euler()
        if self.mode is Mode.NAVIGATE:
            goal_vec = self._goal_vector()
            dist = float(np.linalg.norm(goal_vec))
            bearing = math.atan2(goal_vec[1], goal_vec[0])
        else:
            # Stage 1 does not know about goals. Keeping these slots zero means a
            # stage-1 policy can be loaded into stage 2 without a shape change.
            goal_vec = np.zeros(2)
            dist = 0.0
            bearing = 0.0
        body_vel = self._body_velocity()
        gravity_body = r.T @ np.array([0.0, 0.0, -1.0])

        wl = sd[self._adr_lpos]
        wr = sd[self._adr_rpos]
        o = self._obs
        o[0:4] = sd[self._adr_quat : self._adr_quat + 4]
        o[4:7] = sd[self._adr_gyro : self._adr_gyro + 3] / 10.0
        o[7:10] = sd[self._adr_accel : self._adr_accel + 3] / 10.0
        o[10] = math.atan2(math.sin(wr), math.cos(wr))
        o[11] = math.atan2(math.sin(wl), math.cos(wl))
        o[12] = sd[self._adr_rvel]
        o[13] = sd[self._adr_lvel]
        o[14] = self.data.ctrl[0] / TORQUE_SCALE
        o[15] = self.data.ctrl[1] / TORQUE_SCALE
        o[16] = pitch
        o[17] = roll
        o[18:21] = gravity_body
        o[21:24] = np.clip(body_vel / 4.0, -3.0, 3.0)
        o[24:26] = self._prev_action
        o[26:28] = np.clip(goal_vec / 5.0, -1.0, 1.0)
        o[28] = min(dist / 5.0, 1.0)
        o[29] = math.sin(bearing)
        o[30] = math.cos(bearing)
        o[31] = 1.0 if self._fallen() else 0.0
        # Wheel velocities are rad/s and can reach 80 rad/s at 4 m/s.
        o[12] /= 80.0
        o[13] /= 80.0
        return o

    def _reset_pose(self, rng: np.random.Generator) -> None:
        d = self.data
        mujoco.mj_resetData(self.model, d)
        d.ctrl[:] = 0.0

        if self.randomize:
            x0 = rng.uniform(-0.1, 0.1)
            y0 = rng.uniform(-0.1, 0.1)
            yaw = rng.uniform(-math.pi, math.pi)
            pitch = rng.uniform(-math.radians(3.0), math.radians(3.0))
            roll = rng.uniform(-math.radians(2.0), math.radians(2.0))
        else:
            x0 = y0 = yaw = pitch = roll = 0.0

        d.qpos[0] = x0
        d.qpos[1] = y0
        d.qpos[2] = self._spawn_z + 0.002
        # R = Rz(yaw) @ Ry(pitch) @ Rx(roll)
        cz, sz = math.cos(yaw), math.sin(yaw)
        cy, sy = math.cos(pitch), math.sin(pitch)
        cx, sx = math.cos(roll), math.sin(roll)
        rz = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]])
        ry = np.array([[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]])
        rx = np.array([[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]])
        rot = rz @ ry @ rx
        mujoco.mju_mat2Quat(self._quat, rot.reshape(9))
        d.qpos[3:7] = self._quat
        d.qpos[7:9] = rng.uniform(-math.pi, math.pi, size=2)

        d.qvel[:] = 0.0
        if self.randomize:
            d.qvel[0:2] = rng.uniform(-0.05, 0.05, size=2)
            d.qvel[3:5] = rng.uniform(-0.05, 0.05, size=2)
            d.qvel[6:8] = rng.uniform(-0.2, 0.2, size=2)

        if self.fixed_goal is not None:
            self._goal[:] = self.fixed_goal
        elif self.mode is Mode.NAVIGATE:
            radius = rng.uniform(GOAL_RADIUS_MIN, GOAL_RADIUS_MAX)
            angle = rng.uniform(-math.pi, math.pi)
            self._goal[:] = (x0 + radius * math.cos(angle), y0 + radius * math.sin(angle))
        else:
            self._goal[:] = 0.0

        mujoco.mj_forward(self.model, d)
        self._prev_action[:] = 0.0
        self._prev_dist = float(np.linalg.norm(self._goal_vector()))
        self._steps = 0
        self._stats = EpisodeStats()

    # ------------------------------------------------------------------- gym API
    def reset(self, *, seed: int | None = None, options: dict | None = None):
        super().reset(seed=seed)
        if seed is not None:
            self._np_random_seed = seed
        rng = self.np_random
        self._reset_pose(rng)
        return self._build_obs().copy(), {"goal": self._goal.copy()}

    def set_goal(self, goal: tuple[float, float], *, restart_horizon: bool = True) -> None:
        """Move the navigation goal of the running episode, in world frame.

        Used by playback tools to chain waypoints: the robot state is left
        untouched, and ``restart_horizon`` restarts the step counter so the
        next leg gets a fresh ``episode_steps`` window instead of truncating
        when the old one expires. Balance mode has no goal to set.
        """
        if self.mode is not Mode.NAVIGATE:
            raise RuntimeError("only navigation mode has a goal")
        self._goal[:] = np.asarray(goal, dtype=np.float64)
        self._prev_dist = float(np.linalg.norm(self._goal_vector()))
        if restart_horizon:
            self._steps = 0

    def step(self, action: np.ndarray):
        a = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
        self.data.ctrl[:] = a * TORQUE_SCALE

        for _ in range(self.decimation):
            mujoco.mj_step(self.model, self.data)

        self._steps += 1
        pitch, roll, _ = self._euler()
        body_vel = self._body_velocity()
        yaw_rate = float(self.data.qvel[5])
        goal_vec = self._goal_vector()
        dist = float(np.linalg.norm(goal_vec))
        speed = float(np.linalg.norm(body_vel[0:2]))

        cfg = self.reward_cfg
        reward = cfg.alive + cfg.upright * math.cos(pitch) - cfg.time_step
        beyond = abs(pitch) - math.radians(30.0)
        if beyond > 0.0:
            reward -= cfg.pitch_out_of_band * beyond
        reward -= cfg.pitch_rate * float(self.data.sensordata[self._adr_gyro + 1]) ** 2
        reward -= cfg.linear_velocity * min(speed, 10.0) ** 2
        reward -= cfg.yaw_rate * yaw_rate**2
        reward -= cfg.torque * float(np.sum(a**2))
        reward -= cfg.action_delta * float(np.mean((a - self._prev_action) ** 2))
        if speed > MAX_SPEED:
            reward -= cfg.overspeed * (speed - MAX_SPEED)

        if self.mode is Mode.NAVIGATE:
            reward += cfg.progress * (self._prev_dist - dist)

        finite = bool(np.isfinite(self.data.qpos).all() and np.isfinite(self.data.qvel).all())
        runaway = not finite or float(np.abs(self.data.qvel[self._wheel_dofs]).max()) > MAX_WHEEL_SPEED
        fell = self._fallen() or not finite or abs(pitch) > FALL_PITCH
        success = self.mode is Mode.NAVIGATE and dist < SUCCESS_RADIUS
        if self.mode is Mode.NAVIGATE and success:
            reward += cfg.success
        if fell:
            reward -= cfg.fall

        self._prev_action[:] = a
        self._prev_dist = dist

        terminated = bool(fell or runaway)
        truncated = bool(
            self._steps >= self.episode_steps
            or success
            or abs(self.data.qpos[0]) > WORLD_LIMIT
            or abs(self.data.qpos[1]) > WORLD_LIMIT
        )

        self._stats.return_ += reward
        self._stats.steps = self._steps
        self._stats.pitch_sq_sum += pitch * pitch
        self._stats.fell = self._stats.fell or fell
        self._stats.success = self._stats.success or success
        if success and self._stats.time_to_goal is None:
            self._stats.time_to_goal = self._steps * self.dt

        info = {
            "pitch": pitch,
            "roll": roll,
            "speed": speed,
            "distance": dist,
            "fell": fell or runaway,
            "runaway": runaway,
            "success": success,
            "stats": self._stats,
        }
        return self._build_obs().copy(), float(reward), terminated, truncated, info

    def render(self) -> None:  # pragma: no cover - needs a display
        if self.render_mode != "human":
            return
        if self._viewer is None:
            import mujoco.viewer

            self._viewer = mujoco.viewer.launch_passive(self.model, self.data)
        self._viewer.sync()

    def close(self) -> None:
        if self._viewer is not None:
            self._viewer.close()
            self._viewer = None


def make_env(mode: Mode, seed: int, **kwargs) -> callable:
    """Factory usable by SB3's ``SubprocVecEnv`` (must be a module-level func)."""

    def _init() -> gym.Env:
        env = RustyEnv(mode=mode, **kwargs)
        env.reset(seed=seed)
        env.action_space.seed(seed)
        return env

    return _init
