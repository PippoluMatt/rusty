#!/usr/bin/env python3
"""Own the paused startup and the command sessions of the Gazebo balance trial."""

import hashlib
import json
from math import cos, isfinite, sin
from pathlib import Path
import subprocess
import time
import uuid
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from controller_manager_msgs.msg import ControllerManagerActivity
from controller_manager_msgs.srv import ListControllers, SwitchController, UnloadController
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from ros_gz_interfaces.srv import ControlWorld
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from std_srvs.srv import Trigger
import yaml

BALANCER = 'rusty_lqr'
DRIVE = 'diff_drive_controller'
MANAGER = '/controller_manager'
WORLD = '/world/rusty_balance/control'
PROBE = '/rusty/test/effort_trace'
COMMAND_TIMEOUT_NS = 500_000_000
STEP_NS = 1_000_000
BACKEND_PACKAGES = ('controller_manager', 'diff_drive_controller', 'gz_ros2_control',
                    'ros_gz_bridge', 'gz_sim_vendor')
MOTION_TRIALS = {'timing', 'standing', 'disturbance', 'straight', 'turning', 'timeout',
                 'tilt_cutoff', 'sensor_cutoff', 'orderly_release', 'forced_release',
                 'failed_activation', 'freshness', 'rewind'}


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def values(status):
    return {entry.key: entry.value for entry in status.values}


def backend_versions():
    return {package: ET.parse(Path(get_package_share_directory(package)) / 'package.xml').findtext('version')
            for package in BACKEND_PACKAGES}


def explicit_zero(trace):
    return len(trace) == 2 and all(wheel['force_present'] == '1' and float(wheel['force_nm']) == 0.0
                                   and wheel['velocity_command_present'] == '0' for wheel in trace)


def safe_after_release(trace):
    return len(trace) == 2 and all(wheel['velocity_command_present'] == '0' and
                                   (wheel['force_present'] == '0' or float(wheel['force_nm']) == 0.0)
                                   for wheel in trace)


class StartupError(RuntimeError):
    pass


class BalanceStartup(Node):
    def __init__(self):
        super().__init__('rusty_balance_startup')
        self.phase = self.declare_parameter('phase', 'feedback').value
        self.calibration_path = self.declare_parameter('calibration', '').value
        self.measurements_path = self.declare_parameter('measurements', '').value
        self.spawn_pitch = self.declare_parameter('spawn_pitch', 'equilibrium').value
        self.controllers_file = Path(self.declare_parameter('controllers_file', '').value)
        self.world_file = Path(self.declare_parameter('world_file', '').value)
        self.config_revision = None
        self.world_revision = None
        self.world = self.create_client(ControlWorld, WORLD)
        self.list_controllers = self.create_client(ListControllers, f'{MANAGER}/list_controllers')
        self.switch = self.create_client(SwitchController, f'{MANAGER}/switch_controller')
        self.unload = self.create_client(UnloadController, f'{MANAGER}/unload_controller')
        self.disarm = self.create_client(Trigger, f'/{BALANCER}/disarm')
        self.clock_ns = 0
        self.rewind = False
        self.paused = True
        self.session = ''
        self.armed = False
        self.teleop_sub = None
        self.teleop_publishers = None
        self.input_topic = ''
        self.input_check = 0.0
        self.rejected = 0
        self.relay = None
        self.rearm_stamp = 0
        self.requested = None
        self.trial_fault = None
        self.diagnostic = None
        self.probe = None
        self.last_control_stamp = 0
        self.active_controllers = set()
        self.description = ''
        self.feedback_capture = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '~/status', latched)
        self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.create_subscription(DiagnosticArray, f'/{BALANCER}/diagnostics', self.on_diagnostic,
                                 qos_profile_sensor_data)
        self.create_subscription(DiagnosticArray, PROBE, self.on_probe, qos_profile_sensor_data)
        self.create_subscription(ControllerManagerActivity, f'{MANAGER}/activity', self.on_activity, latched)
        self.create_subscription(String, '/robot_description', self.on_description, latched)
        self.create_subscription(TwistStamped, f'/{DRIVE}/cmd_vel_out', self.on_limited, 10)
        for action in ('disarm', 'rearm', 'shutdown'):
            self.create_service(Trigger, f'~/{action}', self.operator_request(action))

    def on_clock(self, message):
        current = stamp_ns(message.clock)
        if current < self.clock_ns:
            self.rewind = True
            self.close_admission()
        self.clock_ns = current

    def on_description(self, message):
        self.description = message.data

    def on_activity(self, message):
        self.active_controllers = {item.name for item in message.controllers if item.state.label == 'active'}
        if self.armed and not {BALANCER, DRIVE} <= self.active_controllers:
            self.close_admission()

    def on_diagnostic(self, message):
        if not message.status:
            return
        status = message.status[0]
        current = stamp_ns(message.header.stamp)
        info = values(status)
        self.diagnostic = (current, status.message, info)
        if info['active'] == '1':
            self.last_control_stamp = current
        if status.message == 'Faulted':
            self.close_admission()
        if self.feedback_capture is not None and status.message == 'Balancing':
            self.feedback_capture['updates'][current] = info

    def on_probe(self, message):
        if len(message.status) != 3:
            return
        clock = stamp_ns(message.header.stamp)
        info = values(message.status[0])
        wheels = [values(wheel) for wheel in message.status[1:]]
        self.probe = (clock, info, wheels)
        if info['interlocked'] == '1':
            self.rewind = True
            self.close_admission()
        if self.feedback_capture is not None and info['live_wheels'] == '1':
            self.feedback_capture['wheel'][clock] = int(info['state_stamp_ns'])

    def on_limited(self, command):
        if self.feedback_capture is not None:
            self.feedback_capture['commands'][stamp_ns(command.header.stamp)] = command.twist.linear.x

    def operator_request(self, action):
        def request(_request, response):
            if action == 'rearm' and self.trial_fault:
                response.success = False
                response.message = f'Trial stopped on {self.trial_fault}; rearm requires a fresh calibrated run'
                return response
            response.success = self.requested is None and (action != 'rearm' or not self.armed)
            if response.success:
                self.requested = action
                if action != 'rearm':
                    self.close_admission()
            response.message = f'{action} queued' if response.success else 'Request already pending or armed'
            return response
        return request

    def state(self, name, **details):
        self.status_pub.publish(String(data=json.dumps({'state': name, 'session': self.session, **details})))

    def spin_until(self, predicate, deadline, label):
        while rclpy.ok():
            if time.monotonic() >= deadline:
                break
            if predicate():
                return
            rclpy.spin_once(self, timeout_sec=min(0.005, max(0.0, deadline - time.monotonic())))
        raise StartupError(f'Deadline expired: {label}')

    def call(self, client, request, deadline, label, step=False):
        self.spin_until(client.service_is_ready, deadline, f'{label} service discovery')
        future = client.call_async(request)
        if step:
            while not future.done():
                self.step(deadline)
        self.spin_until(future.done, deadline, label)
        response = future.result()
        ok = response and getattr(response, 'success', getattr(response, 'ok', True))
        if not ok:
            raise StartupError(f'{label} failed: {getattr(response, "message", "no successful response")}')
        return response

    def world_control(self, pause, deadline, multi_step=0):
        request = ControlWorld.Request()
        request.world_control.pause = pause
        request.world_control.multi_step = multi_step
        self.call(self.world, request, deadline, 'Gazebo world control')
        self.paused = pause

    def step(self, deadline):
        deadline = min(deadline, time.monotonic() + 1.0)
        previous = self.clock_ns
        self.world_control(True, deadline, multi_step=1)
        self.spin_until(lambda: self.clock_ns > previous, deadline, 'one physics step and /clock')
        if self.clock_ns - previous != STEP_NS or self.rewind:
            raise StartupError(f'Unexpected step size or rewind: {self.clock_ns - previous} ns')

    def validate_calibration(self, config):
        if self.phase not in {'feedback', 'balance', 'trial', 'drive'}:
            raise StartupError(f'Unknown phase: {self.phase}')
        drive = config[DRIVE]['ros__parameters']
        lqr = config[BALANCER]['ros__parameters']
        if drive['wheel_radius'] != lqr['wheel_radius_m'] or drive['wheel_separation'] != lqr['wheel_track_m']:
            raise StartupError('Diff-drive and balance wheel geometry disagree')
        if self.phase == 'feedback':
            return
        if not self.calibration_path:
            raise StartupError('Torque-enabled phases require calibration:=<sampled-model report>')
        report = json.loads(Path(self.calibration_path).read_text())
        model = ET.fromstring(self.description)
        model_xml = '\n'.join(ET.canonicalize(ET.tostring(child, encoding='unicode'), strip_text=True)
                              for child in model if child.tag in ('joint', 'link'))
        pole = report.get('measured_max_pole_magnitude', 1)
        recorded_backend = report.get('measurements', {}).get('backend_versions')
        if recorded_backend and recorded_backend != backend_versions():
            raise StartupError('The Gazebo or ROS control packages changed since the timing capture')
        bindings = {
            'controller YAML': (report.get('controllers_sha256'),
                                hashlib.sha256(self.controllers_file.read_bytes()).hexdigest()),
            'world': (report.get('world_sha256'), hashlib.sha256(self.world_file.read_bytes()).hexdigest()),
            'robot model': (report.get('model_sha256'), hashlib.sha256(model_xml.encode()).hexdigest()),
        }
        stale = [name for name, (recorded, current) in bindings.items() if recorded != current]
        if stale:
            raise StartupError(f'The acceptance report was captured for a different {" and ".join(stale)}; '
                               f'recapture the timing and regenerate {self.calibration_path}')
        if not isinstance(pole, (int, float)) or not 0 <= pole < 1:
            raise StartupError(f'The acceptance report has no stable sampled pole: {self.calibration_path}')
        if self.phase in {'trial', 'drive'}:
            sampled = report.get('sampled_motion', {})
            if not all(sampled.get(name, {}).get('passed') is True
                       for name in ('forward', 'reverse', 'left', 'right', 'combined')):
                raise StartupError('The sampled-model command ramps must pass before motion admission')
        trials = report.get('gazebo_trials', {})
        if any(isinstance(result, dict) and result.get('passed') is False for result in trials.values()):
            raise StartupError('A recorded Gazebo acceptance trial failed')
        if self.phase == 'trial' and not all(trials.get(name, {}).get('passed') is True
                                             for name in ('standing', 'disturbance', 'tilt_cutoff')):
            raise StartupError('Motion trials require accepted standing, disturbance and tilt cutoff evidence')
        if self.phase == 'drive' and not all(trials.get(name, {}).get('passed') is True and
                                             trials[name].get('evidence') for name in MOTION_TRIALS):
            raise StartupError('Keyboard admission requires evidence for all Gazebo acceptance trials')

    def run_process(self, package, executable, arguments):
        program = Path(get_package_prefix(package)) / 'lib' / package / executable
        return subprocess.Popen([str(program), *arguments])

    def spawn(self, deadline):
        self.spin_until(lambda: bool(self.description), deadline, 'robot_description')
        config_bytes = self.controllers_file.read_bytes()
        self.config_revision = hashlib.sha256(config_bytes).hexdigest()
        self.world_revision = hashlib.sha256(self.world_file.read_bytes()).hexdigest()
        config = yaml.safe_load(config_bytes)
        self.validate_calibration(config)
        gains = config[BALANCER]['ros__parameters']
        self.radius = gains['wheel_radius_m']
        self.period_ns = round(gains['sample_period_s'] * 1_000_000_000)
        pitch = gains['pitch_equilibrium_rad'] if self.spawn_pitch == 'equilibrium' else float(self.spawn_pitch)
        if not isfinite(pitch):
            raise StartupError('Spawn pitch must be finite')
        robot = ET.fromstring(self.description)
        joint = robot.find("joint[@name='left_wheel_joint']/origin")
        x, _, z = map(float, joint.attrib['xyz'].split())
        base_z = gains['wheel_radius_m'] + sin(pitch) * x - cos(pitch) * z
        with self.run_process('ros_gz_sim', 'create', ['-world', 'rusty_balance', '-name', 'rusty',
                              '-topic', '/robot_description', '-z', str(base_z), '-P', str(pitch)]) as process:
            try:
                self.spin_until(lambda: process.poll() is not None, deadline, 'Rusty spawn')
            finally:
                if process.poll() is None:
                    process.kill()
            if process.returncode:
                raise StartupError(f'Gazebo create exited with status {process.returncode}')

    def activate(self, deadline, include_broadcaster):
        if (hashlib.sha256(self.controllers_file.read_bytes()).hexdigest() != self.config_revision
                or hashlib.sha256(self.world_file.read_bytes()).hexdigest() != self.world_revision):
            raise StartupError('The configuration changed while Gazebo was running; restart before rearming')
        self.session = f"arm_{uuid.uuid4().hex}"
        self.diagnostic = None
        self.last_control_stamp = 0
        self.state('waiting')
        self.spin_until(lambda: self.probe is not None and self.count_publishers(PROBE) == 1 and
            self.count_publishers("/clock") == 1 and all(
            client.service_is_ready() for client in (self.world, self.list_controllers, self.switch, self.unload)),
            deadline, 'controller manager, world control and effort probe')
        private = f'/rusty/control/{self.session}/cmd_vel'
        arguments = ['--controller-manager', MANAGER, '--controller-manager-timeout', '5',
                     '--switch-timeout', '5', '--service-call-timeout', '5', '--activate-as-group']
        if include_broadcaster:
            arguments += ['--controller', 'joint_state_broadcaster', '--param-file', str(self.controllers_file)]
        arguments += ['--controller', BALANCER, '--param-file', str(self.controllers_file),
                      f'--controller-ros-args=-p enable_effort:={str(self.phase != "feedback").lower()}',
                      '--controller', DRIVE, '--param-file', str(self.controllers_file),
                      f'--controller-ros-args=-r /{DRIVE}/cmd_vel:={private}']
        with self.run_process('controller_manager', 'spawner', arguments) as process:
            try:
                while time.monotonic() < deadline:
                    if self.stop_pending():
                        raise StartupError('Startup interrupted by an operator stop request')
                    if process.poll() not in (None, 0):
                        raise StartupError(f'Group spawner exited with status {process.returncode}')
                    if self.diagnostic and self.diagnostic[1] == 'Faulted' and self.diagnostic[2]['active'] == '1':
                        info = self.diagnostic[2]
                        raise StartupError(f'Balance startup fault: {info["fault"]} '
                                           f'(period {info["period_ns"]} ns, IMU age {info["imu_age_ns"]} ns, '
                                           f'update stamp {self.diagnostic[0]} ns)')
                    if process.poll() == 0 and self.diagnostic and self.diagnostic[1] == 'Balancing' and \
                            self.diagnostic[2]['live_wheels'] == '1':
                        break
                    try:
                        self.step(deadline)
                    except StartupError:
                        if time.monotonic() >= deadline:
                            raise StartupError('Startup deadline expired waiting for live wheels and upright IMU') from None
                        raise
                else:
                    raise StartupError('Startup deadline expired waiting for live wheels and upright IMU')
            finally:
                if process.poll() is None:
                    process.kill()
        self.active_controllers = {item.name for item in self.call(
            self.list_controllers, ListControllers.Request(), deadline, 'active controller list').controller
            if item.state == 'active'}
        if not {BALANCER, DRIVE} <= self.active_controllers:
            raise StartupError('Group switch did not activate both controllers')
        self.armed = True
        if self.phase == 'feedback':
            self.state('feedback_ready')
            if self.measurements_path:
                self.capture_feedback(deadline, private)
            return
        self.world_control(False, deadline)
        self.rearm_stamp = self.clock_ns
        if self.phase in {'trial', 'drive'}:
            channel = 'teleop' if self.phase == 'drive' else 'test/drive'
            public = f'/rusty/{channel}/{self.session}/cmd_vel'
            self.relay = self.create_publisher(TwistStamped, private, 1)
            self.teleop_sub = self.create_subscription(TwistStamped, public, self.on_command, 1)
            self.input_topic = public
            self.teleop_publishers = None
            self.input_check = 0.0
            self.rejected = 0
            self.state('ready', input=public, rearm_stamp_ns=self.rearm_stamp)
            self.get_logger().info(f'Command input {public} ready')
        else:
            self.state('balancing', rearm_stamp_ns=self.rearm_stamp)
        self.get_logger().info(f'Rusty session {self.session} balancing')

    def stop_pending(self):
        return self.requested in {'disarm', 'shutdown'} or self.rewind

    def on_command(self, command):
        if self.relay is None or self.stop_pending() or not self.diagnostic or \
                self.diagnostic[1] != 'Balancing' or not {BALANCER, DRIVE} <= self.active_controllers:
            self.reject('admission closed or the balance chain is not active')
            return
        stamp = stamp_ns(command.header.stamp)
        twist = command.twist
        components = (twist.linear.x, twist.linear.y, twist.linear.z,
                      twist.angular.x, twist.angular.y, twist.angular.z)
        if not all(map(isfinite, components)):
            self.reject('non-finite twist component')
        elif command.header.stamp.nanosec >= 1_000_000_000:
            self.reject('invalid nanosecond stamp field')
        elif stamp <= self.rearm_stamp:
            self.reject('stamp at or before this session rearm')
        elif stamp > self.clock_ns:
            self.reject('stamp ahead of the simulation clock; teleop needs -p use_sim_time:=true')
        elif self.clock_ns - stamp >= COMMAND_TIMEOUT_NS:
            self.reject('stamp older than the 0.5 s command timeout')
        else:
            self.relay.publish(command)

    def reject(self, reason):
        self.rejected += 1
        self.get_logger().warning(
            f'Rejected teleop command ({reason}); {self.rejected} so far on {self.input_topic}',
            throttle_duration_sec=2.0)

    def report_teleop(self):
        # Tell the operator whether a teleop publisher actually reached the session input.
        now = time.monotonic()
        if self.relay is None or now - self.input_check < 1.0:
            return
        self.input_check = now
        count = len(self.get_publishers_info_by_topic(self.input_topic))
        if count == self.teleop_publishers:
            return
        self.teleop_publishers = count
        if count:
            self.get_logger().info(f'Teleop publisher connected on {self.input_topic}')
        else:
            self.get_logger().info(f'Waiting for a command publisher on {self.input_topic}')

    def close_admission(self):
        if self.teleop_sub is not None:
            self.destroy_subscription(self.teleop_sub)
            self.teleop_sub = None
        self.teleop_publishers = None
        if self.relay is not None:
            self.destroy_publisher(self.relay)
            self.relay = None

    def capture_feedback(self, deadline, private):
        self.feedback_capture = {'updates': {}, 'wheel': {}, 'commands': {}}
        publisher = self.create_publisher(TwistStamped, private, 1)
        try:
            self.spin_until(lambda: publisher.get_subscription_count() == 1, deadline, 'private diff-drive input')
            for i in range(160):
                if self.stop_pending():
                    raise StartupError('Feedback capture interrupted')
                if i == 30:
                    command = TwistStamped()
                    command.header.stamp.sec, command.header.stamp.nanosec = divmod(self.clock_ns, 1_000_000_000)
                    command.twist.linear.x = 0.02
                    publisher.publish(command)
                self.step(deadline)
                if i % 2 == 0:
                    # Observe the corresponding update before the next pair of single steps.
                    current = self.clock_ns
                    if current % (2 * STEP_NS) == 0:
                        self.spin_until(lambda: self.last_control_stamp >= current,
                                        min(deadline, time.monotonic() + 1.0), 'balance timing sample')
            capture = self.feedback_capture
        finally:
            self.destroy_publisher(publisher)
            self.feedback_capture = None
        updates = capture['updates']
        periods = [int(update['period_ns']) for update in updates.values()]
        imu_ages = [int(update['imu_age_ns']) for update in updates.values()]
        encoder_ages = [stamp - read_stamp for stamp, read_stamp in capture['wheel'].items()]
        manager_ages = [stamp - int(update['manager_stamp_ns']) for stamp, update in updates.items()]
        if not manager_ages or min(manager_ages) < 0 or max(manager_ages) > STEP_NS:
            raise StartupError('ROS clock is too far from the simulator iteration to pair chain references')
        period_phase = min(updates) % self.period_ns
        delays = []
        unaligned_delays = []
        for stamp, command in capture['commands'].items():
            if command <= 0.0:
                continue
            # Diff drive stamps cmd_vel_out with the manager's ROS clock. Map that
            # clock value to the corresponding simulator control iteration.
            production_stamp = stamp + (period_phase - stamp) % self.period_ns
            for update_stamp, update in updates.items():
                if (update_stamp >= production_stamp and abs(float(update['left_reference']) * self.radius - command) < 1e-7
                        and abs(float(update['right_reference']) * self.radius - command) < 1e-7):
                    delays.append(update_stamp - production_stamp)
                    unaligned_delays.append(update_stamp - stamp)
                    break
        if len(periods) < 20 or not encoder_ages or len(delays) < 5 or min(imu_ages) < 0:
            raise StartupError(f'Inadequate timing capture ({len(periods)} updates, {len(delays)} reference matches)')
        report = {'period_min_ns': min(periods), 'period_max_ns': max(periods),
                  'period_p99_ns': sorted(periods)[int(0.99 * (len(periods) - 1))],
                  'imu_age_max_ns': max(imu_ages), 'encoder_age_max_ns': max(encoder_ages),
                  'reference_delay_max_ns': max(delays), 'sample_updates': len(periods),
                  'sample_reference_matches': len(delays), 'backend_versions': backend_versions(),
                  'ros_clock_lag_max_ns': max(manager_ages),
                  'reference_delay_unaligned_max_ns': max(unaligned_delays),
                  'update_order': 'balancer_then_diff_drive' if min(delays) == self.period_ns
                  else 'diff_drive_then_balancer' if max(delays) == 0 else 'mixed'}
        Path(self.measurements_path).write_text(json.dumps(report, indent=2) + '\n')
        self.get_logger().info(f'Feedback timing recorded in {self.measurements_path}: {report}')

    def zero_ack(self):
        if not self.diagnostic or not self.probe:
            return False
        _, mode, info = self.diagnostic
        first_zero = int(info['first_zero_stamp_ns'])
        probe_stamp, _, trace = self.probe
        return (mode == 'Faulted' and info['active'] == '1' and info['zero_write'] == '1' and
                0 < first_zero < probe_stamp and explicit_zero(trace))

    def deactivate(self):
        self.close_admission()
        if not self.armed:
            return
        self.armed = False
        deadline = time.monotonic() + 5.0
        self.call(self.disarm, Trigger.Request(), deadline, 'Rusty disarm')
        if self.paused:
            while not self.zero_ack():
                self.step(deadline)
        else:
            self.spin_until(self.zero_ack, deadline, 'controller and pre-physics two-wheel zero')
        zero_stamp = int(self.diagnostic[2]['first_zero_stamp_ns'])
        probe_stamp = self.probe[0]
        self.get_logger().info(f'Both efforts zero at physics input ({probe_stamp - zero_stamp} ns after zero write)')
        request = SwitchController.Request()
        request.deactivate_controllers = [DRIVE, BALANCER]
        request.strictness = SwitchController.Request.STRICT
        request.timeout.sec = 5
        self.call(self.switch, request, deadline, 'group deactivation', step=self.paused)
        self.spin_until(lambda: not {BALANCER, DRIVE} & self.active_controllers, deadline, 'inactive chain')
        switch_stamp = self.clock_ns
        if self.paused:
            self.step(deadline)
        self.spin_until(lambda: self.probe and self.probe[0] > switch_stamp, deadline, 'post-release effort observation')
        if not safe_after_release(self.probe[2]):
            raise StartupError('Unexpected wheel command after release')
        self.world_control(True, deadline)
        self.call(self.unload, UnloadController.Request(name=DRIVE), time.monotonic() + 5.0,
                  'discard old diff-drive session', step=True)
        details = {'trial_fault': self.trial_fault} if self.trial_fault else {}
        self.state('disarmed', **details)

    def abort(self, reason):
        self.close_admission()
        self.state('failed', reason=str(reason))
        self.get_logger().error(str(reason))
        if self.disarm.service_is_ready():
            try:
                self.call(self.disarm, Trigger.Request(), time.monotonic() + 1.0, 'abort disarm')
            except (StartupError, RuntimeError) as error:
                self.get_logger().error(str(error))
        if self.world.service_is_ready():
            try:
                self.world_control(True, time.monotonic() + 1.0)
            except (StartupError, RuntimeError) as error:
                self.get_logger().error(str(error))
        if self.diagnostic and self.diagnostic[2]['active'] == '1' and not self.zero_ack():
            self.get_logger().error('Ending the failed run without advancing physics for a zero acknowledgement')
        self.stop_server()

    def stop_server(self):
        try:
            subprocess.run(['gz', 'service', '-s', '/server_control', '--reqtype', 'gz.msgs.ServerControl',
                            '--reptype', 'gz.msgs.Boolean', '--timeout', '1000', '--req', 'stop: true'],
                           timeout=2, check=False, capture_output=True)
        except (OSError, subprocess.TimeoutExpired):
            # The launch also tears down the Gazebo process when the coordinator exits.
            pass

    def run(self, deadline):
        self.spawn(deadline)
        self.activate(deadline, include_broadcaster=True)
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.005)
            self.report_teleop()
            request, self.requested = self.requested, None
            if self.rewind:
                raise StartupError('Simulation time rewound; restart Gazebo and the controller manager before rearming')
            if self.armed and not {BALANCER, DRIVE} <= self.active_controllers:
                raise StartupError('Controller ownership lost during a balance session')
            faulted = self.diagnostic and self.diagnostic[1] == 'Faulted' and self.diagnostic[2]['active'] == '1'
            if request in {'disarm', 'shutdown'} or (self.armed and faulted):
                if faulted:
                    cause = self.diagnostic[2]['fault']
                    self.get_logger().warning(f'Balance fault: {cause}')
                    if self.phase == 'trial':
                        self.trial_fault = cause
                self.deactivate()
                if request == 'shutdown':
                    self.stop_server()
                    return
            elif request == 'rearm' and not self.armed:
                self.activate(time.monotonic() + 30.0, include_broadcaster=False)


def main():
    deadline = time.monotonic() + 30.0
    rclpy.init()
    node = BalanceStartup()
    try:
        node.run(deadline)
    except (StartupError, OSError, ValueError, RuntimeError) as error:
        if rclpy.ok():
            node.abort(error)
            return 1
    except KeyboardInterrupt:
        pass
    finally:
        node.close_admission()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
