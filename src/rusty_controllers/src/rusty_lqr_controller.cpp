#include "rusty_controllers/rusty_lqr_controller.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <optional>
#include <stdexcept>

#include "balance_control.hpp"
#include "rusty_controllers/gazebo_iteration.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "realtime_tools/realtime_thread_safe_box.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2/LinearMath/Matrix3x3.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "urdf/model.hpp"

namespace rusty_controllers
{
namespace
{
using controller_interface::CallbackReturn;
using controller_interface::InterfaceConfiguration;
using controller_interface::interface_configuration_type;
using controller_interface::return_type;
using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using hardware_interface::HW_IF_EFFORT;
using hardware_interface::HW_IF_POSITION;
using hardware_interface::HW_IF_VELOCITY;
using Trigger = std_srvs::srv::Trigger;
using Imu = sensor_msgs::msg::Imu;
using namespace std::chrono_literals;

std::atomic<int64_t> gazebo_stamp_ns{};
std::atomic<bool> clear_efforts{};

constexpr int64_t kMaxImuAgeNs = 10'000'000;
constexpr auto kProbeTopic = "/rusty/test/effort_trace";
constexpr std::array kWheels{"left_wheel_joint", "right_wheel_joint"};

enum class Mode {waiting, balancing, faulted};
enum class Fault {none, disarm, time, wheels, imu_rejected, imu_age, start_pose, tilt,
    invalid_control, write, interface_loss};
constexpr std::array kModes{"Waiting", "Balancing", "Faulted"};
constexpr std::array kFaults{"none", "disarm", "control_time", "wheel_feedback", "imu_rejected",
    "imu_age", "start_pose", "tilt", "invalid_control", "effort_write", "interface_loss"};

struct ImuSnapshot
{
    int64_t stamp{};
    uint64_t sequence{};
    uint64_t rejected{};
    uint64_t bad_posture{};
    uint64_t first_valid{};
    bool first_pose_tilted{};
    double pitch{};
    double pitch_rate{};
};

struct DiagnosticSnapshot
{
    Mode mode{Mode::waiting};
    Fault fault{Fault::none};
    bool active{};
    bool wheel_valid{};
    bool live_wheels{};
    bool zero_write{};
    int64_t activation_stamp{};
    int64_t stamp{};
    int64_t manager_stamp{};
    int64_t manager_period{};
    int64_t imu_age{-1};
    int64_t imu_stamp{};
    int64_t imu_gap{};
    int64_t fault_stamp{};
    int64_t first_zero_stamp{};
    int64_t reference_change_stamp{};
    double period{};
    double pitch{};
    double pitch_rate{};
    Wheels wheel_position{};
    Wheels wheel_velocity{};
    BalanceOutput output{};
};

bool upright(double pitch, double rate)
{
    return std::abs(pitch) <= kUprightPitch && std::abs(rate) <= kUprightPitchRate;
}

template<typename Handle>
Handle * find_handle(std::vector<Handle> & handles, const char * joint, const char * interface)
{
    const auto found = std::find_if(handles.begin(), handles.end(), [&](const auto & handle) {
        return handle.get_prefix_name() == joint && handle.get_interface_name() == interface;
    });
    return found == handles.end() ? nullptr : &*found;
}

bool present(const DiagnosticStatus & status, const char * key)
{
    return std::any_of(status.values.begin(), status.values.end(), [&](const auto & value) {
        return value.key == key && value.value == "1";
    });
}
}  // namespace

void set_gazebo_iteration_stamp(int64_t stamp_ns) noexcept
{
    gazebo_stamp_ns.store(stamp_ns, std::memory_order_relaxed);
}

int64_t gazebo_iteration_stamp() noexcept
{
    return gazebo_stamp_ns.load(std::memory_order_relaxed);
}

void request_gazebo_effort_clear() noexcept
{
    clear_efforts.store(true, std::memory_order_relaxed);
}

bool take_gazebo_effort_clear() noexcept
{
    return clear_efforts.exchange(false, std::memory_order_relaxed);
}

struct RustyLQRController::Impl
{
    BalanceGains gains;
    BalanceControl control;
    tf2::Quaternion base_from_imu{0, 0, 0, 1};
    std::string imu_frame;
    bool enable_effort{};
    std::array<hardware_interface::LoanedCommandInterface *, 2> effort{};
    std::array<hardware_interface::LoanedStateInterface *, 2> position{};
    std::array<hardware_interface::LoanedStateInterface *, 2> velocity{};
    std::array<hardware_interface::CommandInterface::SharedPtr, 2> references;
    std::array<hardware_interface::StateInterface::SharedPtr, 2> states;
    rclcpp::Subscription<Imu>::SharedPtr imu_sub;
    rclcpp::Subscription<DiagnosticArray>::SharedPtr probe_sub;
    rclcpp::Publisher<DiagnosticArray>::SharedPtr diagnostics;
    rclcpp::Service<Trigger>::SharedPtr disarm_service;
    rclcpp::TimerBase::SharedPtr diagnostic_timer;
    realtime_tools::RealtimeThreadSafeBox<ImuSnapshot> imu_box;
    realtime_tools::RealtimeThreadSafeBox<DiagnosticSnapshot> diagnostic_box;
    std::atomic<int64_t> live_probe_stamp{};
    std::atomic<uint64_t> imu_sequence{};
    std::atomic<bool> disarm{};
    ImuSnapshot received_imu;
    ImuSnapshot imu;
    DiagnosticSnapshot snapshot;
    std::atomic<uint64_t> activation_sequence{};
    uint64_t seen_rejection{};
    uint64_t seen_bad_posture{};
    int64_t counted_imu_stamp{};
    int64_t published_stamp{-1};
    bool published_active{};
    unsigned int upright_samples{};
    bool encoder_fault{};
};

RustyLQRController::RustyLQRController() : data_(std::make_unique<Impl>()) {}
RustyLQRController::~RustyLQRController() = default;

CallbackReturn RustyLQRController::on_init()
{
    try {
        for (const auto * name : {"sample_period_s", "period_min_s", "period_max_s",
            "wheel_radius_m", "wheel_track_m", "pitch_equilibrium_rad", "yaw_inertia_kg_m2",
            "longitudinal_ff_nm_per_mps2", "pitch_ff_rad_per_mps2", "yaw_ff_nm_per_radps2"})
        {
            auto_declare<double>(name, 0.0);
        }
        for (const auto * name : {"lqr_k", "wheel_effort_max_nm", "speed_pi", "yaw_pi"}) {
            auto_declare<std::vector<double>>(name, {});
        }
        auto_declare<std::string>("imu_frame", "imu_link");
        auto_declare<bool>("enable_effort", false);
    } catch (const std::exception & error) {
        RCLCPP_ERROR(get_node()->get_logger(), "%s", error.what());
        return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
}

InterfaceConfiguration RustyLQRController::command_interface_configuration() const
{
    InterfaceConfiguration config{interface_configuration_type::INDIVIDUAL, {}};
    for (const auto * wheel : kWheels) {
        config.names.emplace_back(std::string(wheel) + "/" + HW_IF_EFFORT);
    }
    return config;
}

InterfaceConfiguration RustyLQRController::state_interface_configuration() const
{
    InterfaceConfiguration config{interface_configuration_type::INDIVIDUAL, {}};
    for (const auto * wheel : kWheels) {
        config.names.emplace_back(std::string(wheel) + "/" + HW_IF_POSITION);
        config.names.emplace_back(std::string(wheel) + "/" + HW_IF_VELOCITY);
    }
    return config;
}

std::vector<hardware_interface::CommandInterface::SharedPtr>
RustyLQRController::on_export_reference_interfaces_list()
{
    for (std::size_t wheel = 0; wheel < kWheels.size(); ++wheel) {
        data_->references[wheel] = std::make_shared<hardware_interface::CommandInterface>(
            std::string(get_node()->get_name()) + "/" + kWheels[wheel], HW_IF_VELOCITY, "double", "0");
    }
    return {data_->references.begin(), data_->references.end()};
}

std::vector<hardware_interface::StateInterface::SharedPtr>
RustyLQRController::on_export_state_interfaces_list()
{
    for (std::size_t wheel = 0; wheel < kWheels.size(); ++wheel) {
        data_->states[wheel] = std::make_shared<hardware_interface::StateInterface>(
            std::string(get_node()->get_name()) + "/" + kWheels[wheel], HW_IF_VELOCITY, "double", "0");
    }
    return {data_->states.begin(), data_->states.end()};
}

CallbackReturn RustyLQRController::on_configure(const rclcpp_lifecycle::State &)
{
    auto node = get_node();
    auto & data = *data_;
    try {
        auto scalar = [&](const char * name) { return node->get_parameter(name).as_double(); };
        auto load_array = [&](const char * name, auto & array) {
            const auto param = node->get_parameter(name);
            const auto & values = param.as_double_array();
            if (values.size() != array.size()) {
                throw std::invalid_argument(std::string("Wrong parameter length: ") + name);
            }
            std::copy(values.begin(), values.end(), array.begin());
        };
        auto & gains = data.gains;
        gains.sample_period = scalar("sample_period_s");
        gains.period_min = scalar("period_min_s");
        gains.period_max = scalar("period_max_s");
        gains.radius = scalar("wheel_radius_m");
        gains.track = scalar("wheel_track_m");
        gains.equilibrium_pitch = scalar("pitch_equilibrium_rad");
        gains.yaw_inertia = scalar("yaw_inertia_kg_m2");
        gains.longitudinal_ff = scalar("longitudinal_ff_nm_per_mps2");
        gains.pitch_ff = scalar("pitch_ff_rad_per_mps2");
        gains.yaw_ff = scalar("yaw_ff_nm_per_radps2");
        load_array("lqr_k", gains.lqr);
        load_array("wheel_effort_max_nm", gains.effort_max);
        load_array("speed_pi", gains.speed_pi);
        load_array("yaw_pi", gains.yaw_pi);
        data.imu_frame = node->get_parameter("imu_frame").as_string();
        data.enable_effort = node->get_parameter("enable_effort").as_bool();
        if (!gains.valid() || std::abs(get_update_rate() * gains.sample_period - 1.0) > 1e-6 ||
            std::abs(gains.yaw_ff - 2.0 * gains.radius * gains.yaw_inertia / gains.track) > 1e-6 ||
            !node->get_parameter("use_sim_time").as_bool())
        {
            throw std::invalid_argument("Invalid balance gains, geometry or simulation clock");
        }
        urdf::Model robot;
        if (!robot.initString(get_robot_description())) {
            throw std::invalid_argument("No valid robot description");
        }
        const auto imu = robot.getLink(data.imu_frame);
        const auto mount = imu ? imu->parent_joint : nullptr;
        if (!mount || mount->type != urdf::Joint::FIXED || mount->parent_link_name != "base_link") {
            throw std::invalid_argument("IMU frame must be fixed to base_link");
        }
        const auto & rotation = mount->parent_to_joint_origin_transform.rotation;
        data.base_from_imu = {rotation.x, rotation.y, rotation.z, rotation.w};
        if (!std::isfinite(data.base_from_imu.length2()) ||
            std::abs(data.base_from_imu.length2() - 1.0) > 1e-6)
        {
            throw std::invalid_argument("Invalid IMU mount rotation");
        }
        for (std::size_t wheel = 0; wheel < kWheels.size(); ++wheel) {
            const auto joint = robot.getJoint(kWheels[wheel]);
            const auto link = joint ? robot.getLink(joint->child_link_name) : nullptr;
            const auto collision = link && link->collision ? link->collision->geometry : nullptr;
            const auto sphere = std::dynamic_pointer_cast<urdf::Sphere>(collision);
            if (!joint || joint->type != urdf::Joint::CONTINUOUS ||
                joint->parent_link_name != "base_link" || !joint->limits ||
                joint->axis.x != 0.0 || joint->axis.y != 1.0 || joint->axis.z != 0.0 ||
                !std::isfinite(joint->limits->effort) || joint->limits->effort < gains.effort_max[wheel] ||
                !std::isfinite(joint->limits->velocity) || joint->limits->velocity < kWheelReferenceLimit ||
                !sphere || std::abs(sphere->radius - gains.radius) > 1e-6)
            {
                throw std::invalid_argument(std::string("Invalid wheel joint, cap or radius: ") + kWheels[wheel]);
            }
        }
        const auto left = robot.getJoint(kWheels[0])->parent_to_joint_origin_transform.position;
        const auto right = robot.getJoint(kWheels[1])->parent_to_joint_origin_transform.position;
        if (std::abs(left.y - right.y - gains.track) > 1e-6 ||
            std::abs(left.x - right.x) > 1e-6 || std::abs(left.z - right.z) > 1e-6)
        {
            throw std::invalid_argument("Wheel joint origins do not match the axle geometry");
        }
    } catch (const std::exception & error) {
        RCLCPP_ERROR(node->get_logger(), "%s", error.what());
        return CallbackReturn::ERROR;
    }

    data.received_imu = {};
    data.imu_box.set(ImuSnapshot{});
    data.live_probe_stamp.store(0);
    data.imu_sub = node->create_subscription<Imu>("/rusty/imu", rclcpp::SensorDataQoS().keep_last(1),
        [this](const Imu & message) { receive_imu(message); });
    data.probe_sub = node->create_subscription<DiagnosticArray>(kProbeTopic, rclcpp::SensorDataQoS(),
        [this](const DiagnosticArray & trace) {
            const auto stamp = rclcpp::Time(trace.header.stamp).nanoseconds();
            if (stamp > 0 && !trace.status.empty() && present(trace.status.front(), "live_wheels")) {
                data_->live_probe_stamp.store(stamp);
            }
        });
    data.disarm_service = node->create_service<Trigger>("~/disarm",
        [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
            data_->disarm.store(true);
            response->success = true;
            response->message = "Disarm requested; wait for controller and Gazebo zero-effort acknowledgement";
        });
    data.diagnostics = node->create_publisher<DiagnosticArray>("~/diagnostics", rclcpp::SensorDataQoS());
    data.diagnostic_timer = node->create_wall_timer(1ms, [this] { publish_diagnostics(); });
    return CallbackReturn::SUCCESS;
}

CallbackReturn RustyLQRController::on_cleanup(const rclcpp_lifecycle::State &)
{
    data_->diagnostic_timer.reset();
    data_->disarm_service.reset();
    data_->imu_sub.reset();
    data_->probe_sub.reset();
    data_->diagnostics.reset();
    return CallbackReturn::SUCCESS;
}

CallbackReturn RustyLQRController::on_activate(const rclcpp_lifecycle::State &)
{
    auto & data = *data_;
    for (std::size_t wheel = 0; wheel < kWheels.size(); ++wheel) {
        const auto * name = kWheels[wheel];
        data.effort[wheel] = find_handle(command_interfaces_, name, HW_IF_EFFORT);
        data.position[wheel] = find_handle(state_interfaces_, name, HW_IF_POSITION);
        data.velocity[wheel] = find_handle(state_interfaces_, name, HW_IF_VELOCITY);
    }
    data.snapshot = {};
    data.snapshot.activation_stamp = gazebo_iteration_stamp();
    data.activation_sequence = data.imu_sequence.load();
    data.imu = {};
    data.seen_bad_posture = 0;
    data.seen_rejection = 0;
    data.counted_imu_stamp = 0;
    data.upright_samples = 0;
    data.encoder_fault = false;
    data.disarm.store(false);
    data.control.reset();
    bool valid = write_effort({});
    valid = read_wheels(data.snapshot.wheel_position, data.snapshot.wheel_velocity) && valid;
    for (std::size_t wheel = 0; wheel < kWheels.size(); ++wheel) {
        const bool ref_zero = data.references[wheel] && data.references[wheel]->set_value(0.0);
        const bool seeded = data.states[wheel] && data.states[wheel]->set_value(
            valid ? data.snapshot.wheel_velocity[wheel] : 0.0);
        valid = valid && ref_zero && seeded;
    }
    if (!valid) {
        request_gazebo_effort_clear();
        RCLCPP_ERROR(get_node()->get_logger(), "Activation failed to seed wheel interfaces and write zero effort");
        return CallbackReturn::ERROR;
    }
    data.snapshot.active = true;
    (void)data.diagnostic_box.try_set(data.snapshot);
    return CallbackReturn::SUCCESS;
}

CallbackReturn RustyLQRController::on_deactivate(const rclcpp_lifecycle::State &)
{
    auto & data = *data_;
    const bool zero = write_effort({});
    if (data.snapshot.mode != Mode::faulted || !data.snapshot.zero_write || !zero) {
        RCLCPP_ERROR(get_node()->get_logger(), "Deactivation without a successful latched zero write");
        data.snapshot.fault = Fault::interface_loss;
        data.snapshot.fault_stamp = gazebo_iteration_stamp();
        request_gazebo_effort_clear();
    }
    data.snapshot.active = false;
    data.snapshot.mode = Mode::faulted;
    data.snapshot.zero_write = zero;
    data.control.reset();
    data.effort.fill(nullptr);
    data.position.fill(nullptr);
    data.velocity.fill(nullptr);
    data.diagnostic_box.set(data.snapshot);
    return CallbackReturn::SUCCESS;
}

bool RustyLQRController::write_effort(const Wheels & effort)
{
    bool both = true;
    for (std::size_t wheel = 0; wheel < effort.size(); ++wheel) {
        auto * handle = data_->effort[wheel];
        bool written = handle && handle->set_value(effort[wheel], 1);
        if (handle && !written) {
            written = handle->set_value(effort[wheel], 1);
        }
        both = written && both;
    }
    return both;
}

bool RustyLQRController::read_wheels(Wheels & position, Wheels & velocity) const
{
    bool valid = true;
    for (std::size_t wheel = 0; wheel < position.size(); ++wheel) {
        const auto pos = data_->position[wheel] ? data_->position[wheel]->get_optional(1) : std::nullopt;
        const auto vel = data_->velocity[wheel] ? data_->velocity[wheel]->get_optional(1) : std::nullopt;
        valid = valid && pos && vel && std::isfinite(*pos) && std::isfinite(*vel);
        position[wheel] = pos.value_or(0.0);
        velocity[wheel] = vel.value_or(0.0);
    }
    return valid;
}

void RustyLQRController::receive_imu(const Imu & message)
{
    auto & data = *data_;
    auto & sample = data.received_imu;
    const auto sequence = data.imu_sequence.fetch_add(1) + 1;
    const auto & header = message.header;
    const int64_t stamp = int64_t{header.stamp.sec} * 1'000'000'000 + header.stamp.nanosec;
    const auto & orientation = message.orientation;
    const auto & omega = message.angular_velocity;
    tf2::Quaternion world_from_imu(orientation.x, orientation.y, orientation.z, orientation.w);
    const auto norm = world_from_imu.length2();
    if (header.frame_id != data.imu_frame || header.stamp.sec < 0 ||
        header.stamp.nanosec >= 1'000'000'000 || stamp <= sample.stamp ||
        message.orientation_covariance[0] == -1.0 || message.angular_velocity_covariance[0] == -1.0 ||
        !std::isfinite(norm) || std::abs(norm - 1.0) > 0.02 ||
        !std::isfinite(omega.x) || !std::isfinite(omega.y) || !std::isfinite(omega.z))
    {
        sample.rejected = sequence;
    } else {
        world_from_imu.normalize();
        const tf2::Matrix3x3 world_from_base(world_from_imu * data.base_from_imu.inverse());
        sample.stamp = stamp;
        sample.sequence = sequence;
        sample.pitch = std::asin(std::clamp(-world_from_base[2][0], -1.0, 1.0));
        const auto session_start = data.activation_sequence.load();
        if (sample.first_valid <= session_start) {
            sample.first_valid = sequence;
            sample.first_pose_tilted = std::abs(sample.pitch) > kUprightPitch;
        }
        sample.pitch_rate = tf2::quatRotate(data.base_from_imu, tf2::Vector3(omega.x, omega.y, omega.z)).y();
        if (!upright(sample.pitch, sample.pitch_rate)) {
            sample.bad_posture = sequence;
        }
    }
    data.imu_box.set(sample);
}

return_type RustyLQRController::update_reference_from_subscribers(
    const rclcpp::Time &, const rclcpp::Duration &)
{
    return return_type::OK;
}

return_type RustyLQRController::update_and_write_commands(
    const rclcpp::Time & time, const rclcpp::Duration & period)
{
    auto & data = *data_;
    auto & state = data.snapshot;
    const auto stamp = gazebo_iteration_stamp();
    const auto previous_stamp = state.stamp;
    const auto previous_manager_stamp = state.manager_stamp;
    state.stamp = stamp;
    state.manager_stamp = time.nanoseconds();
    state.manager_period = period.nanoseconds();
    state.period = previous_stamp > 0 ? static_cast<double>(stamp - previous_stamp) * 1e-9 : 0.0;
    auto fault = [&](Fault cause) {
        if (state.mode != Mode::faulted) {
            state.mode = Mode::faulted;
            state.fault = cause;
            state.fault_stamp = stamp;
            data.control.reset();
        }
    };

    const bool valid_wheels = read_wheels(state.wheel_position, state.wheel_velocity);
    data.encoder_fault = data.encoder_fault || !valid_wheels;
    state.wheel_valid = !data.encoder_fault;
    const auto probe_stamp = data.live_probe_stamp.load();
    state.live_wheels = probe_stamp > state.activation_stamp && probe_stamp <= stamp && valid_wheels;
    bool exported = true;
    for (std::size_t wheel = 0; wheel < kWheels.size(); ++wheel) {
        const bool written = data.states[wheel]->set_value(state.wheel_valid ? state.wheel_velocity[wheel] : 0.0);
        exported = exported && written;
    }
    if (!exported) {
        data.encoder_fault = true;
        state.wheel_valid = false;
        for (const auto & state_handle : data.states) {
            (void)state_handle->set_value(0.0);
        }
    }
    if (const auto imu = data.imu_box.try_get()) {
        if (imu->stamp > data.imu.stamp && data.imu.stamp > 0) {
            state.imu_gap = imu->stamp - data.imu.stamp;
        }
        data.imu = *imu;
    }
    const auto & imu = data.imu;
    const auto activation_sequence = data.activation_sequence.load();
    const bool session_imu = imu.sequence > activation_sequence && imu.stamp > state.activation_stamp;
    const auto age = session_imu ? stamp - imu.stamp : -1;
    state.imu_age = age;
    state.imu_stamp = session_imu ? imu.stamp : 0;
    state.pitch = imu.pitch;
    state.pitch_rate = imu.pitch_rate;
    const bool valid_time = stamp > 0 && stamp > previous_stamp &&
        state.manager_stamp >= previous_manager_stamp && state.manager_stamp <= stamp &&
        stamp - state.manager_stamp <= kMaxImuAgeNs && state.manager_period >= 0 &&
        (previous_stamp == 0 ||
            (state.period >= data.gains.period_min && state.period <= data.gains.period_max));
    if (data.disarm.load()) {
        fault(Fault::disarm);
    } else if (!valid_wheels || !exported) {
        fault(Fault::wheels);
    } else if (!valid_time || (session_imu && age < 0)) {
        fault(Fault::time);
    } else if (session_imu && std::abs(state.pitch) >= kTiltCutoff) {
        fault(Fault::tilt);
    }

    if (state.mode == Mode::waiting) {
        if (imu.rejected > activation_sequence && imu.rejected > data.seen_rejection) {
            data.upright_samples = 0;
            data.seen_rejection = imu.rejected;
        }
        if (imu.bad_posture > activation_sequence && imu.bad_posture > data.seen_bad_posture) {
            data.seen_bad_posture = imu.bad_posture;
            data.upright_samples = 0;
        }
        if (session_imu && imu.first_valid > activation_sequence && imu.first_pose_tilted) {
            fault(Fault::start_pose);
        }
        if (!session_imu || age > kMaxImuAgeNs) {
            data.upright_samples = 0;
        } else if (state.mode == Mode::waiting && imu.stamp > data.counted_imu_stamp &&
            imu.sequence > data.seen_rejection && upright(state.pitch, state.pitch_rate))
        {
            data.counted_imu_stamp = imu.stamp;
            ++data.upright_samples;
        }
        if (state.mode == Mode::waiting && data.upright_samples >= 3 && state.live_wheels) {
            state.mode = Mode::balancing;
        }
    }
    const auto previous_reference = state.output.references;
    state.output = {};
    if (state.mode == Mode::balancing) {
        if (imu.rejected > std::max(activation_sequence, data.seen_rejection)) {
            fault(Fault::imu_rejected);
        } else if (!session_imu || age > kMaxImuAgeNs) {
            fault(Fault::imu_age);
        } else {
            Wheels references{};
            if (is_in_chained_mode()) {
                for (std::size_t wheel = 0; wheel < references.size(); ++wheel) {
                    references[wheel] = data.references[wheel]->get_optional().value_or(0.0);
                }
            }
            state.output = data.control.step(data.gains,
                {state.wheel_position, state.wheel_velocity, references, state.pitch, state.pitch_rate, state.period});
            if (!state.output.valid) {
                fault(Fault::invalid_control);
            }
        }
    }
    if (state.output.references != previous_reference) {
        state.reference_change_stamp = stamp;
    }
    if (!data.enable_effort || state.mode != Mode::balancing) {
        state.output.effort = {};
    }
    bool written = write_effort(state.output.effort);
    if (!written) {
        fault(Fault::write);
        state.output.effort = {};
        written = write_effort({});
    }
    state.zero_write = written && state.output.effort == Wheels{};
    if (state.mode == Mode::faulted && state.zero_write && state.first_zero_stamp == 0) {
        state.first_zero_stamp = stamp;
    }
    (void)data.diagnostic_box.try_set(state);
    return return_type::OK;
}

void RustyLQRController::publish_diagnostics()
{
    auto & data = *data_;
    const auto sample = data.diagnostic_box.try_get();
    if (!sample || (sample->active == data.published_active && sample->stamp == data.published_stamp)) {
        return;
    }
    const auto & state = *sample;
    data.published_stamp = state.stamp;
    data.published_active = state.active;
    DiagnosticArray report;
    report.header.stamp = rclcpp::Time(std::max<int64_t>(0, state.stamp), RCL_ROS_TIME);
    report.header.frame_id = "base_link";
    auto & status = report.status.emplace_back();
    status.name = get_node()->get_name();
    status.hardware_id = "rusty";
    status.message = kModes[static_cast<std::size_t>(state.mode)];
    status.level = state.mode == Mode::faulted ? DiagnosticStatus::ERROR : DiagnosticStatus::OK;
    auto add = [&](const char * key, const auto & value) {
        auto & entry = status.values.emplace_back();
        entry.key = key;
        entry.value = std::to_string(value);
    };
    auto & cause = status.values.emplace_back();
    cause.key = "fault";
    cause.value = kFaults[static_cast<std::size_t>(state.fault)];
    add("active", state.active);
    add("activation_stamp_ns", state.activation_stamp);
    add("wheel_valid", state.wheel_valid);
    add("live_wheels", state.live_wheels);
    add("zero_write", state.zero_write);
    add("fault_stamp_ns", state.fault_stamp);
    add("first_zero_stamp_ns", state.first_zero_stamp);
    add("imu_stamp_ns", state.imu_stamp);
    add("imu_age_ns", state.imu_age);
    add("imu_gap_ns", state.imu_gap);
    add("period_ns", std::llround(state.period * 1e9));
    add("manager_stamp_ns", state.manager_stamp);
    add("manager_period_ns", state.manager_period);
    add("effort_enabled", data.enable_effort);
    add("pitch", state.pitch);
    add("pitch_rate", state.pitch_rate);
    add("reference_change_stamp_ns", state.reference_change_stamp);
    add("left_reference", state.output.references[0]);
    add("right_reference", state.output.references[1]);
    add("left_position", state.wheel_position[0]);
    add("right_position", state.wheel_position[1]);
    add("left_velocity", state.wheel_velocity[0]);
    add("right_velocity", state.wheel_velocity[1]);
    add("speed", state.output.speed);
    add("yaw_rate", state.output.yaw_rate);
    add("pitch_reference", state.output.pitch_reference);
    add("left_requested_effort", state.output.requested_effort[0]);
    add("right_requested_effort", state.output.requested_effort[1]);
    add("left_effort", state.output.effort[0]);
    add("right_effort", state.output.effort[1]);
    add("saturated", state.output.saturated);
    add("motion_scale", state.output.motion_scale);
    add("priority_effort", state.output.priority_effort);
    data.diagnostics->publish(report);
}
}  // namespace rusty_controllers

PLUGINLIB_EXPORT_CLASS(rusty_controllers::RustyLQRController, controller_interface::ChainableControllerInterface)
