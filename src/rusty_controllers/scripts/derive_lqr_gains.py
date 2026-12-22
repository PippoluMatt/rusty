#!/usr/bin/env python3
"""Derive Rusty's sampled model and validate measured Gazebo delays."""

import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.linalg import solve_discrete_are
import yaml

PERIOD = 0.002
PERIOD_RANGE = (0.0015, 0.0025)
WHEEL_REFERENCE_LIMIT = 80.0
LONGITUDINAL_ACCELERATION_LIMIT = 0.5
YAW_ACCELERATION_LIMIT = 2.0
LEAN_LIMIT_DEG = 6.0
CAP_PITCH_DEG = 25.0
PI_SCALE = 4.0
BEGIN = '    # BEGIN DERIVED MODEL AND GAINS'
END = '    # END DERIVED MODEL AND GAINS'


def vector(element, attribute, default=(0.0, 0.0, 0.0)):
    if element is None or attribute not in element.attrib:
        return np.array(default)
    result = np.fromstring(element.attrib[attribute], sep=' ')
    if result.shape != (3,) or not np.isfinite(result).all():
        raise ValueError(f'Invalid {attribute} in the URDF or world')
    return result


def rotation(roll, pitch, yaw):
    cr, cp, cy = np.cos([roll, pitch, yaw])
    sr, sp, sy = np.sin([roll, pitch, yaw])
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def transform(origin):
    return rotation(*vector(origin, 'rpy')), vector(origin, 'xyz')


def inertia_at(mass, inertia, offset):
    return inertia + mass * (np.dot(offset, offset) * np.eye(3) - np.outer(offset, offset))


def zoh(a, b, dt):
    # Exponentiate the augmented continuous system, including the input hold.
    size = a.shape[0]
    matrix = np.zeros((size + 1, size + 1))
    matrix[:size, :size] = a * dt
    matrix[:size, size:] = b * dt
    norm = np.linalg.norm(matrix, np.inf)
    squarings = int(np.ceil(np.log2(max(1.0, norm))))
    matrix /= 2 ** squarings
    term = result = np.eye(size + 1)
    for order in range(1, 21):
        term = term @ matrix / order
        result = result + term
    for _ in range(squarings):
        result = result @ result
    return result[:size, :size], result[:size, size:]


def solve_lqr(ad, bd, q, r):
    ctrb = np.hstack([np.linalg.matrix_power(ad, order) @ bd for order in range(len(ad))])
    if np.linalg.matrix_rank(ctrb) != len(ad):
        raise ValueError('Sampled model is uncontrollable')
    p = solve_discrete_are(ad, bd, q, r)
    gain = np.linalg.solve(r + bd.T @ p @ bd, bd.T @ p @ ad)
    poles = np.linalg.eigvals(ad - bd @ gain)
    if not np.isfinite(gain).all() or not np.all(np.abs(poles) < 1):
        raise ValueError('Nominal sampled LQR is unstable')
    return gain[0], poles


def derive(urdf_bytes, world, input_weight_scale=1.0):
    if not np.isfinite(input_weight_scale) or input_weight_scale <= 0:
        raise ValueError('LQR input weight scale must be finite and positive')
    robot = ET.fromstring(urdf_bytes)
    if robot.find('ros2_control') is None:
        raise ValueError('Expand the Gazebo Xacro profile before deriving gains')
    links = {link.attrib['name']: link for link in robot.findall('link')}
    joints = {joint.attrib['name']: joint for joint in robot.findall('joint')}
    wheels = [joints[f'{side}_wheel_joint'] for side in ('left', 'right')]
    wheel_links = [joint.find('child').attrib['link'] for joint in wheels]
    locations = [transform(joint.find('origin'))[1] for joint in wheels]
    axle = (locations[0] + locations[1]) / 2
    track = locations[0][1] - locations[1][1]
    radii = [float(links[name].find('collision/geometry/sphere').attrib['radius'])
             for name in wheel_links]
    radius = radii[0]
    if (track <= 0 or radius <= 0 or not np.allclose(radii, radius)
            or not np.allclose(locations[0][[0, 2]], locations[1][[0, 2]])
            or any(not np.allclose(transform(joint.find('origin'))[0] @ vector(joint.find('axis'), 'xyz'),
                                   [0, 1, 0]) for joint in wheels)):
        raise ValueError('Invalid wheel geometry or axes')
    gravity_vector = np.fromstring(ET.parse(world).findtext('world/gravity'), sep=' ')
    gravity = float(np.linalg.norm(gravity_vector))
    if not np.allclose(gravity_vector, [0, 0, -gravity]) or not gravity > 0:
        raise ValueError('Gravity must point down in the world frame')

    incoming = {joint.find('child').attrib['link']: joint for joint in joints.values()}

    def to_base(link):
        if link == 'base_link':
            return np.eye(3), np.zeros(3)
        joint = incoming[link]
        if joint.attrib['type'] != 'fixed' and joint not in wheels:
            raise ValueError(f'Unexpected non-rigid link {link}')
        parent_r, parent_t = to_base(joint.find('parent').attrib['link'])
        joint_r, joint_t = transform(joint.find('origin'))
        return parent_r @ joint_r, parent_t + parent_r @ joint_t

    bodies = {}
    for name, link in links.items():
        inertial = link.find('inertial')
        mass = float(inertial.find('mass').attrib['value'])
        if not np.isfinite(mass) or mass <= 0:
            raise ValueError(f'Invalid mass for {name}')
        values = inertial.find('inertia').attrib
        tensor = np.array([[float(values['i' + ''.join(sorted((i, j)))])
                            for j in 'xyz'] for i in 'xyz'])
        if not np.isfinite(tensor).all() or min(np.linalg.eigvalsh(tensor)) <= 0:
            raise ValueError(f'Invalid inertia for {name}')
        body_r, body_t = to_base(name)
        inertial_r, inertial_t = transform(inertial.find('origin'))
        axes = body_r @ inertial_r
        bodies[name] = (mass, axes @ tensor @ axes.T, body_t + body_r @ inertial_t - axle)

    fixed = [entry for name, entry in bodies.items() if name not in wheel_links]
    mass = sum(entry[0] for entry in fixed)
    com = sum(m * offset for m, _, offset in fixed) / mass
    height = float(np.hypot(com[0], com[2]))
    equilibrium = float(-np.arctan2(com[0], com[2]))
    if not height > 0 or abs(equilibrium) >= np.deg2rad(5):
        raise ValueError('The body cannot start at the expected upright equilibrium')
    upright = rotation(0, equilibrium, 0)
    spin = [bodies[name][1][1, 1] for name in wheel_links]
    mxx = mass + sum(bodies[name][0] + ji / radius**2 for name, ji in zip(wheel_links, spin))
    jy = sum(inertia_at(m, inertia, offset)[1, 1] for m, inertia, offset in fixed)
    j_yaw = sum(inertia_at(m, upright @ inertia @ upright.T, upright @ offset)[2, 2]
                for m, inertia, offset in bodies.values()) + sum(spin) * (track / (2 * radius))**2
    coupling = mass * height
    restoring = mass * gravity * height
    matrix = np.array([[mxx, coupling], [coupling, jy]])
    if min(np.linalg.eigvalsh(matrix)) <= 0 or not j_yaw > 0:
        raise ValueError('Nonpositive plant inertia')
    p = np.linalg.solve(matrix, [0.0, restoring])
    q = np.linalg.solve(matrix, [1 / radius, -1.0])
    a = np.zeros((4, 4))
    a[:2, 2:] = np.eye(2)
    a[2:, 1] = p
    b = np.array([[0.0], [0.0], [q[0]], [q[1]]])
    cancel = abs(p[1] * np.deg2rad(CAP_PITCH_DEG) / q[1])
    caps = [min(cancel, float(joint.find('limit').attrib['effort'])) for joint in wheels]
    if any(not np.isfinite(cap) or cap <= 0 for cap in caps):
        raise ValueError('Invalid wheel torque cap')
    weights = 1 / np.array([0.05, np.deg2rad(2), 0.02, 0.25])**2
    input_weight_seed = 1 / (2 * min(caps))**2
    input_weight = input_weight_seed * input_weight_scale
    ad, bd = zoh(a, b, PERIOD)
    gain, poles = solve_lqr(ad, bd, np.diag(weights), np.array([[input_weight]]))
    bandwidth = min(-np.log(abs(poles))) / (6 * PERIOD)
    pi = [float(PI_SCALE * 2 * bandwidth), float(PI_SCALE * bandwidth**2),
          float(PI_SCALE * bandwidth)]
    parameters = {
        'sample_period_s': PERIOD, 'period_min_s': PERIOD_RANGE[0], 'period_max_s': PERIOD_RANGE[1],
        'wheel_radius_m': radius, 'wheel_track_m': float(track), 'pitch_equilibrium_rad': equilibrium,
        'yaw_inertia_kg_m2': float(j_yaw), 'longitudinal_ff_nm_per_mps2': float(radius * mxx),
        'pitch_ff_rad_per_mps2': float((coupling + radius * mxx) / restoring),
        'yaw_ff_nm_per_radps2': float((2 * radius / track) * j_yaw), 'lqr_k': gain.tolist(),
        'wheel_effort_max_nm': np.asarray(caps).tolist(), 'speed_pi': pi, 'yaw_pi': pi,
    }
    # XML attribute ordering and the install path to the controller YAML are immaterial.
    model_xml = '\n'.join(ET.canonicalize(ET.tostring(child, encoding='unicode'), strip_text=True)
                          for child in robot if child.tag in ('joint', 'link'))
    revision = hashlib.sha256(model_xml.encode()).hexdigest()
    provenance = {
        'model_sha256': revision, 'gravity_mps2': gravity, 'body_mass_kg': mass,
        'body_com_height_m': height, 'body_pitch_inertia_kg_m2': float(jy),
        'wheel_masses_kg': [bodies[name][0] for name in wheel_links],
        'wheel_spin_inertias_kg_m2': [float(value) for value in spin],
        'q_diagonal': weights.tolist(), 'r_seed': float(input_weight_seed),
        'r_scale': input_weight_scale, 'r': float(input_weight),
        'nominal_poles': [[float(pole.real), float(pole.imag)] for pole in poles],
        'a': a.tolist(), 'b': b.tolist(),
    }
    return parameters, provenance


def sampled_check(parameters, provenance, measurements):
    """Linearized combined PI/LQR at rest with separate held IMU and encoder delays."""
    required = ('period_min_ns', 'period_max_ns', 'imu_age_max_ns', 'encoder_age_max_ns',
                'reference_delay_max_ns')
    for name in required:
        if type(measurements.get(name)) is not int or measurements[name] < 0:
            raise ValueError(f'Missing or invalid measured {name}')
    if not parameters['period_min_s'] * 1e9 <= measurements['period_min_ns'] <= \
            measurements['period_max_ns'] <= parameters['period_max_s'] * 1e9:
        raise ValueError('Measured controller periods leave the configured envelope')
    if measurements['imu_age_max_ns'] > 10_000_000:
        raise ValueError('Measured IMU age exceeds 10 ms')
    if measurements['reference_delay_max_ns'] > measurements['period_max_ns']:
        raise ValueError('Wheel reference delay exceeds one control update')
    if measurements['encoder_age_max_ns'] > measurements['period_max_ns']:
        raise ValueError('Encoder feedback delay exceeds one control update')
    a, b = np.array(provenance['a']), np.array(provenance['b'])
    gain = np.array(parameters['lqr_k'])
    worst = 0.0
    for dt in {parameters['period_min_s'], parameters['period_max_s'], parameters['sample_period_s']}:
        ad, bd = zoh(a, b, dt)
        # Independent delayed encoder and IMU samples, including the angle/rate correction.
        imu_max = int(np.ceil(measurements['imu_age_max_ns'] / (dt * 1e9)))
        encoder_max = int(np.ceil(measurements['encoder_age_max_ns'] / (dt * 1e9)))
        reference_delay = int(np.ceil(measurements['reference_delay_max_ns'] / (dt * 1e9)))
        radius = parameters['wheel_radius_m']
        kp, ki, _ = parameters['speed_pi']
        yaw_kp, yaw_ki, _ = parameters['yaw_pi']
        feedforward = parameters['longitudinal_ff_nm_per_mps2'] + gain[1] * parameters['pitch_ff_rad_per_mps2']
        for imu_delay in range(imu_max + 1):
            for encoder_delay in range(encoder_max + 1):
                history = 5 * (1 + max(imu_delay, encoder_delay))
                first_command = history + 2
                command_pair = first_command + 2 * reference_delay
                size = first_command + 2 * (reference_delay + 2)

                def step(state):
                    result = np.zeros(size)
                    x, pitch, v, pitch_rate, yaw = state[:5]
                    enc_x, enc_pitch, enc_v, enc_rate, enc_yaw = state[5 * encoder_delay:5 * encoder_delay + 5]
                    _, imu_pitch, _, imu_rate, _ = state[5 * imu_delay:5 * imu_delay + 5]
                    measured = np.array([enc_x + radius * (imu_pitch - enc_pitch), imu_pitch,
                                         enc_v + radius * (imu_rate - enc_rate), imu_rate])
                    speed_ref, yaw_ref, old_speed_ref, old_yaw_ref = state[command_pair:command_pair + 4]
                    speed_error = speed_ref - measured[2]
                    yaw_error = yaw_ref - enc_yaw
                    a_long = (speed_ref - old_speed_ref) / dt + kp * speed_error + state[history]
                    a_yaw = (yaw_ref - old_yaw_ref) / dt + yaw_kp * yaw_error + state[history + 1]
                    u = -gain @ measured + gain[2] * speed_ref + feedforward * a_long
                    result[:4] = ad @ [x, pitch, v, pitch_rate] + bd[:, 0] * u
                    result[0] -= dt * speed_ref
                    result[4] = yaw + dt * a_yaw
                    result[5:history] = state[:history - 5]
                    result[history] = state[history] + dt * ki * speed_error
                    result[history + 1] = state[history + 1] + dt * yaw_ki * yaw_error
                    # The stock controller supplies an exogenous command to the first slot.
                    result[first_command + 2:] = state[first_command:-2]
                    return result

                combined = np.column_stack([step(basis) for basis in np.eye(size)])
                # At zero speed the PI integral and position offset admit a family of
                # stationary equilibria. Check stability transverse to that exact mode.
                equilibrium = np.zeros(size)
                equilibrium[:history:5] = 1.0
                equilibrium[history] = gain[0] / feedforward
                if not np.allclose(combined @ equilibrium, equilibrium, atol=1e-12, rtol=0):
                    raise ValueError('The combined model lost its stationary equilibrium')
                basis, _ = np.linalg.qr(equilibrium[:, None], mode='complete')
                transverse = basis[:, 1:]
                poles = np.linalg.eigvals(transverse.T @ combined @ transverse)
                worst = max(worst, float(np.max(np.abs(poles))))
    if not worst < 1:
        raise ValueError(f'Combined sampled loop is unstable (maximum pole magnitude {worst:.9f})')
    return worst


def saturation_check(parameters, plant, measurements, drive):
    """Replay the nominal command ramp with the production allocation and measured delays."""
    dt = parameters['sample_period_s']
    ad, bd = zoh(np.array(plant['a']), np.array(plant['b']), dt)
    gain = np.array(parameters['lqr_k'])
    radius, track = parameters['wheel_radius_m'], parameters['wheel_track_m']
    caps = np.array(parameters['wheel_effort_max_nm'])
    linear = drive.get('linear.x', {})
    angular = drive.get('angular.z', {})
    bounds = np.array([
        linear.get('max_acceleration', LONGITUDINAL_ACCELERATION_LIMIT),
        angular.get('max_acceleration', YAW_ACCELERATION_LIMIT),
    ])
    pitch_ff = parameters['pitch_ff_rad_per_mps2']
    eff_ff = parameters['longitudinal_ff_nm_per_mps2']
    yaw_ff = parameters['yaw_ff_nm_per_radps2']
    pi = np.array([parameters['speed_pi'], parameters['yaw_pi']])
    delays = [int(np.ceil(measurements[key] / (dt * 1e9))) for key in
              ('imu_age_max_ns', 'encoder_age_max_ns', 'reference_delay_max_ns')]
    imu_delay, encoder_delay, reference_delay = delays
    forward, reverse = linear.get('max_velocity', 0.02), linear.get('min_velocity', -0.02)
    left_turn, right_turn = angular.get('max_velocity', 0.10), angular.get('min_velocity', -0.10)
    results = {}
    long_accel = min(bounds[0], np.deg2rad(LEAN_LIMIT_DEG) / pitch_ff)
    for name, demand in [('forward', [forward, 0.0]), ('reverse', [reverse, 0.0]),
                         ('left', [0.0, left_turn]), ('right', [0.0, right_turn]),
                         ('combined', [forward, left_turn])]:
        demand = np.array(demand)
        demand_peak_wheel = (abs(demand[0]) + track * abs(demand[1]) / 2) / radius
        settled_reference = demand / max(1.0, demand_peak_wheel / WHEEL_REFERENCE_LIMIT)
        hold_time = max(abs(demand[0]) / long_accel, abs(demand[1]) / bounds[1]) + 2.0
        stop_time = hold_time + max(abs(demand[0]) / long_accel, abs(demand[1]) / bounds[1]) + 1.0
        state = np.zeros(5)
        states = [state.copy()] * (max(imu_delay, encoder_delay) + 1)
        commands = [np.zeros(2)] * (reference_delay + 1)
        integral = old_reference = limited = np.zeros(2)
        xref = 0.0
        peak = 0.0
        settled_error = np.zeros(2)
        stop_error = np.zeros(2)
        saturation_steps = 0
        for index in range(round((stop_time + 5.0) / dt)):
            elapsed = index * dt
            target = demand if elapsed < hold_time else np.zeros(2)
            limited = limited + np.clip(target - limited, -bounds * dt, bounds * dt)
            commands.append(limited.copy())
            commands.pop(0)
            vref, yawref = commands[0]
            wheel_ref = np.array([vref - track * yawref / 2, vref + track * yawref / 2]) / radius
            reference = commands[0] / max(1.0, float(np.max(np.abs(wheel_ref))) / WHEEL_REFERENCE_LIMIT)
            enc_x, enc_pitch, enc_v, enc_rate, yaw = states[-1 - encoder_delay]
            _, pitch, _, pitch_rate, _ = states[-1 - imu_delay]
            x = enc_x + radius * (pitch - enc_pitch)
            speed = enc_v + radius * (pitch_rate - enc_rate)
            error = reference - [speed, yaw]
            raw = (reference - old_reference) / dt + pi[:, 0] * error + integral
            old_reference = reference
            accel = np.clip(raw, -bounds, bounds)
            accel[0] = np.clip(accel[0], -np.deg2rad(LEAN_LIMIT_DEG) / pitch_ff,
                               np.deg2rad(LEAN_LIMIT_DEG) / pitch_ff)
            xref = np.clip(xref + dt * reference[0], x - 0.05, x + 0.05)
            reserved = np.clip(-(gain[1] * pitch + gain[3] * pitch_rate) / 2, -min(caps), min(caps))
            motion = (-gain[0] * (x - xref) + gain[1] * pitch_ff * accel[0] +
                      gain[2] * (reference[0] - speed) + eff_ff * accel[0])
            differential = yaw_ff * accel[1]
            increments = np.array([motion - differential, motion + differential]) / 2
            scale = 1.0
            for cap, change in zip(caps, increments):
                if change != 0:
                    margin = (cap - np.copysign(1, change) * reserved) / abs(change)
                    scale = min(scale, max(0.0, margin))
            effort = reserved + scale * increments
            integral = np.clip(integral + dt * (pi[:, 1] * error + pi[:, 2] * (scale * accel - raw)),
                               -bounds, bounds)
            saturation_steps += scale < 1 or abs(reserved) == min(caps)
            state = np.r_[ad @ state[:4] + bd[:, 0] * effort.sum(),
                          state[4] + dt * (effort[1] - effort[0]) / yaw_ff]
            states.append(state.copy())
            states.pop(0)
            peak = max(peak, abs(state[1] + parameters['pitch_equilibrium_rad']))
            if hold_time - 0.5 <= elapsed < hold_time:
                settled_error = np.maximum(settled_error, np.abs(state[[2, 4]] - settled_reference))
            if elapsed >= stop_time:
                stop_error = np.maximum(stop_error, np.abs(state[[2, 4]]))
            if peak >= np.deg2rad(35):
                break
        result = {'peak_pitch_deg': float(np.rad2deg(peak)), 'saturation_steps': int(saturation_steps),
                  'settled_error': settled_error.tolist(), 'stop_error': stop_error.tolist()}
        result['passed'] = bool(peak < np.deg2rad(35) and np.all(settled_error <= [0.005, 0.03])
                                and np.all(stop_error <= [0.005, 0.03]))
        results[name] = result
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('urdf', type=Path)
    parser.add_argument('world', type=Path)
    parser.add_argument('--controllers', type=Path, help='Controller YAML to check or update')
    parser.add_argument('--input-weight-scale', type=float, default=1.0,
                        help='Multiply the initial DARE input weight for Gazebo calibration')
    parser.add_argument('--write', action='store_true', help='Replace the generated YAML block')
    parser.add_argument('--measurements', type=Path, help='Measured timing JSON from the feedback run')
    parser.add_argument('--report', type=Path, help='Save the calibration record for this exact configuration')
    args = parser.parse_args()
    if (args.write or args.report) and not args.controllers:
        parser.error('--write and --report require --controllers')
    if args.report and not args.measurements:
        parser.error('--report requires measured timing')
    urdf = args.urdf.read_bytes()
    parameters, provenance = derive(urdf, args.world, args.input_weight_scale)
    if args.write:
        before, _, remaining = args.controllers.read_text().partition(BEGIN)
        _, separator, after = remaining.partition(END)
        if not separator:
            parser.error('Controller YAML has no generated block delimiters')
        comments = {key: value for key, value in provenance.items() if key not in ('a', 'b')}
        generated = ''.join(f'    # {key} {json.dumps(value)}\n' for key, value in comments.items())
        generated += ''.join(f'    {key}: {json.dumps(value)}\n' for key, value in parameters.items())
        args.controllers.write_text(before + BEGIN + '\n' + generated + END + after)
    config = yaml.safe_load(args.controllers.read_text()) if args.controllers else {}
    if args.controllers:
        lqr = config['rusty_lqr']['ros__parameters']
        if not all(key in lqr and np.shape(lqr[key]) == np.shape(value) and
                   np.allclose(lqr[key], value, rtol=1e-10, atol=1e-12)
                   for key, value in parameters.items()):
            parser.error('Controller YAML differs from the derived model')
    if args.measurements:
        measurements = json.loads(args.measurements.read_text())
        worst = sampled_check(parameters, provenance, measurements)
        provenance['measured_max_pole_magnitude'] = worst
        provenance['measurements'] = measurements
        drive = config.get('diff_drive_controller', {}).get('ros__parameters', {})
        provenance['sampled_motion'] = saturation_check(parameters, provenance, measurements, drive)
        if args.report:
            report = dict(provenance, controllers_sha256=hashlib.sha256(args.controllers.read_bytes()).hexdigest(),
                          world_sha256=hashlib.sha256(args.world.read_bytes()).hexdigest())
            args.report.write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps({'model': provenance, 'parameters': parameters}, indent=2))


if __name__ == '__main__':
    main()
