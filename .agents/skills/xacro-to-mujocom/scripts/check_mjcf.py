#!/usr/bin/env python3
"""Load and exercise models and scenes produced by the Edgerunner workflow."""

import argparse
from pathlib import Path

import mujoco as mj
import numpy as np


def require(condition, message):
    if not condition:
        raise ValueError(message)


def check(path, edgerunner):
    model = mj.MjModel.from_xml_path(str(path.resolve()))
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    initial_contacts = data.ncon
    free = np.count_nonzero(model.jnt_type == mj.mjtJoint.mjJNT_FREE)
    n = model.nu
    require((model.nq, model.nv) == (7*free + n, 6*free + n), "expected one motor per scalar joint")
    require((model.nsensor, model.nsensordata) == (3 + 3*n, 10 + 3*n), "unexpected sensor count")
    imu = model.site(model.sensor(0).objid[0]).name
    require(imu.endswith("_imu"), "first sensor must reference the IMU site")
    frame = imu.removesuffix("_imu")
    sensors = [f"{frame}_{s}" for s in ("orientation", "angular_velocity", "linear_acceleration")]
    joints = [model.joint(i) for i in range(model.njnt) if model.jnt_type[i] != mj.mjtJoint.mjJNT_FREE]
    for i, joint in enumerate(joints):
        name = joint.name
        actuator = model.actuator(i)
        require(actuator.name == name and actuator.trnid[0] == joint.id, f"miswired motor {name}")
        speed = model.numeric(f"{name}_velocity_limit").data
        require(speed.size == 1 and np.isfinite(speed[0]) and speed[0] > 0, f"bad velocity limit on {name}")
        if edgerunner:
            np.testing.assert_allclose(speed, 10)
        unit = "force" if joint.type[0] == mj.mjtJoint.mjJNT_SLIDE else "torque"
        sensors += [f"{name}_{suffix}" for suffix in ("position", "velocity", unit)]
    require(sensors == [model.sensor(i).name for i in range(model.nsensor)], "unexpected sensor order")
    require(np.all(model.actuator_ctrllimited) and np.all(model.actuator_forcelimited), "missing motor clamp")
    bounds = model.actuator_ctrlrange
    np.testing.assert_allclose(model.actuator_forcerange, bounds)
    np.testing.assert_allclose(bounds[:, 0], -bounds[:, 1])
    require(np.all(bounds[:, 1] > 0), "invalid effort limits")
    if edgerunner:
        require((model.nq, model.nv, n, model.nsensor) == (17, 16, 10, 33), "unexpected Edgerunner dimensions")
        require(frame == "base_link" and model.joint("root_joint").type[0] == mj.mjtJoint.mjJNT_FREE,
                "unexpected Edgerunner root or IMU")
        np.testing.assert_allclose(bounds[:, 1], 50)
        for side in ("left", "right"):
            wheel = model.geom(f"{side}_wheel_link_geom")
            require(wheel.type[0] == mj.mjtGeom.mjGEOM_CYLINDER, "expected a cylinder wheel")
            bottom = data.geom_xpos[wheel.id, 2] - wheel.size[0]
            np.testing.assert_allclose(bottom, 0.001, atol=1e-6)
    for column in (0, 1):
        mj.mj_resetData(model, data)
        data.ctrl[:] = 10 * bounds[:, column]
        mj.mj_step(model, data)
        np.testing.assert_allclose(data.actuator_force, bounds[:, column], atol=1e-9)
        for state in (data.qpos, data.qvel, data.qacc, data.sensordata):
            require(np.isfinite(state).all(), "non-finite state after one step")
        require(not np.any(data.warning.number), "MuJoCo reported a warning")
    print(f"{path} OK   nq={model.nq} nv={model.nv} motors={n} sensors={model.nsensor} "
          f"sensor_values={model.nsensordata} initial_contacts={initial_contacts} "
          f"max_effort={bounds[:, 1].max(initial=0):g}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", type=Path, nargs="+", help="robot and/or scene XML paths")
    parser.add_argument("--edgerunner", action="store_true", help="also check the original Edgerunner baseline")
    args = parser.parse_args()
    for path in args.paths:
        check(path, args.edgerunner)
