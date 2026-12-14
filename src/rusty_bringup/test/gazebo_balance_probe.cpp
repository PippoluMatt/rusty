#include <array>
#include <atomic>
#include <chrono>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/World.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointTransmittedWrench.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/JointVelocityCmd.hh>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rusty_controllers/gazebo_iteration.hpp"

namespace rusty_bringup
{
namespace
{
using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
namespace sim = gz::sim;
namespace components = gz::sim::components;
constexpr auto kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr std::array kNames{"left_wheel_joint", "right_wheel_joint"};

int64_t nanoseconds(const std::chrono::steady_clock::duration & duration)
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(duration).count();
}

template<typename Component>
double axis_value(const sim::EntityComponentManager & ecm, sim::Entity joint)
{
    const auto * component = ecm.Component<Component>(joint);
    return component && !component->Data().empty() ? component->Data().front() : kNaN;
}

bool wrench_valid(const sim::EntityComponentManager & ecm, sim::Entity joint)
{
    const auto * wrench = ecm.Component<components::JointTransmittedWrench>(joint);
    if (!wrench || !wrench->Data().has_force() || !wrench->Data().has_torque()) {
        return false;
    }
    const auto & force = wrench->Data().force();
    const auto & torque = wrench->Data().torque();
    return std::isfinite(force.x()) && std::isfinite(force.y()) && std::isfinite(force.z()) &&
        std::isfinite(torque.x()) && std::isfinite(torque.y()) && std::isfinite(torque.z());
}
}  // namespace

class GazeboBalanceProbe final : public sim::System, public sim::ISystemConfigure,
    public sim::ISystemPreUpdate, public sim::ISystemPostUpdate, public sim::ISystemReset
{
public:
    ~GazeboBalanceProbe() override
    {
        if (executor_) {
            executor_->cancel();
        }
        if (subscription_thread_.joinable()) {
            subscription_thread_.join();
        }
        if (context_ && context_->is_valid()) {
            context_->shutdown("Gazebo balance probe stopped");
        }
    }

    void Configure(const sim::Entity & entity, const std::shared_ptr<const sdf::Element> &,
        sim::EntityComponentManager &, sim::EventManager &) override
    {
        world_ = sim::World(entity);
        context_ = std::make_shared<rclcpp::Context>();
        context_->init(0, nullptr);
        node_ = std::make_shared<rclcpp::Node>("rusty_gazebo_balance_probe",
            rclcpp::NodeOptions().context(context_));
        trace_ = node_->create_publisher<DiagnosticArray>("/rusty/test/effort_trace",
            rclcpp::SensorDataQoS());
        diag_ = node_->create_subscription<DiagnosticArray>("/rusty_lqr/diagnostics",
            rclcpp::SensorDataQoS(), [this](const DiagnosticArray & message) {
                if (message.status.empty()) {
                    return;
                }
                const auto & status = message.status.front();
                int64_t fault = 0;
                int64_t zero = 0;
                for (const auto & item : status.values) {
                    if (item.key == "fault_stamp_ns") {
                        std::from_chars(item.value.data(), item.value.data() + item.value.size(), fault);
                    } else if (item.key == "first_zero_stamp_ns") {
                        std::from_chars(item.value.data(), item.value.data() + item.value.size(), zero);
                    }
                }
                fault_stamp_.store(fault);
                zero_stamp_.store(zero);
            });
        rclcpp::ExecutorOptions options;
        options.context = context_;
        executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(options);
        executor_->add_node(node_);
        subscription_thread_ = std::thread([this] { executor_->spin(); });
    }

    void Reset(const sim::UpdateInfo & info, sim::EntityComponentManager & ecm) override
    {
        interlocked_ = true;
        next_heartbeat_ = {};
        previous_stamp_ = nanoseconds(info.simTime);
        state_stamp_ = 0;
        rusty_controllers::set_gazebo_iteration_stamp(previous_stamp_);
        if (discover(ecm)) {
            clear_commands(ecm);
            observe(info, ecm, true);
            publish_observation(info, true);
        }
    }

    void PreUpdate(const sim::UpdateInfo & info, sim::EntityComponentManager & ecm) override
    {
        const auto stamp = nanoseconds(info.simTime);
        if (info.dt < std::chrono::steady_clock::duration::zero() || stamp < previous_stamp_) {
            interlocked_ = true;
            next_heartbeat_ = {};
        }
        previous_stamp_ = stamp;
        rusty_controllers::set_gazebo_iteration_stamp(stamp);
        if (!discover(ecm)) {
            return;
        }
        const bool released = rusty_controllers::take_gazebo_effort_clear();
        if (released) {
            release_clear_stamp_ = stamp;
        }
        if (interlocked_ || released) {
            clear_commands(ecm);
        }
        if (info.paused && !interlocked_ && (seen_physics_ ||
            std::chrono::steady_clock::now() < next_heartbeat_)) {
            return;
        }
        observe(info, ecm, info.paused);
    }

    void PostUpdate(const sim::UpdateInfo & info, const sim::EntityComponentManager &) override
    {
        if (base_ == sim::kNullEntity || (info.paused &&
            ((seen_physics_ && !interlocked_) || std::chrono::steady_clock::now() < next_heartbeat_))) {
            return;
        }
        if (!info.paused) {
            state_stamp_ = nanoseconds(info.simTime);
        }
        if (observation_.iteration == info.iterations) {
            publish_observation(info, info.paused);
        }
    }

private:
    void observe(const sim::UpdateInfo & info, const sim::EntityComponentManager & ecm, bool paused)
    {
        observation_.stamp = nanoseconds(info.simTime);
        observation_.state_stamp = state_stamp_;
        observation_.iteration = info.iterations;
        observation_.pose = sim::worldPose(base_, ecm);
        observation_.live = !paused && state_stamp_ > 0 && state_stamp_ < observation_.stamp;
        for (std::size_t wheel = 0; wheel < joints_.size(); ++wheel) {
            const auto entity = joints_[wheel];
            auto & sample = observation_.wheels[wheel];
            sample.force_present = ecm.Component<components::JointForceCmd>(entity) != nullptr;
            sample.velocity_command = ecm.Component<components::JointVelocityCmd>(entity) != nullptr;
            sample.force = axis_value<components::JointForceCmd>(ecm, entity);
            sample.position_present = ecm.Component<components::JointPosition>(entity) != nullptr;
            sample.velocity_present = ecm.Component<components::JointVelocity>(entity) != nullptr;
            sample.position = axis_value<components::JointPosition>(ecm, entity);
            sample.velocity = axis_value<components::JointVelocity>(ecm, entity);
            sample.wrench = wrench_valid(ecm, entity);
            observation_.live = observation_.live && sample.wrench &&
                std::isfinite(sample.position) && std::isfinite(sample.velocity);
        }
    }

    void publish_observation(const sim::UpdateInfo & info, bool paused)
    {
        DiagnosticArray trace;
        trace.header.stamp = rclcpp::Time(observation_.stamp, RCL_ROS_TIME);
        trace.header.frame_id = "world";
        auto & status = trace.status.emplace_back();
        status.name = "rusty_gazebo_effort";
        status.hardware_id = "rusty";
        status.message = interlocked_ ? "Rewind interlock latched" : "Pre-physics wheel observation";
        status.level = interlocked_ ? DiagnosticStatus::ERROR : DiagnosticStatus::OK;
        auto add = [](DiagnosticStatus & target, const char * key, const auto & value) {
            auto & item = target.values.emplace_back();
            item.key = key;
            if constexpr (std::is_floating_point_v<std::decay_t<decltype(value)>>) {
                // Preserve both exact zero and small, nonzero force commands in the trace.
                char buffer[48];
                std::snprintf(buffer, sizeof(buffer), "%.17g", value);
                item.value = buffer;
            } else {
                item.value = std::to_string(value);
            }
        };
        add(status, "live_wheels", observation_.live);
        add(status, "iteration", info.iterations);
        add(status, "state_stamp_ns", observation_.state_stamp);
        add(status, "interlocked", interlocked_);
        add(status, "paused", paused);
        add(status, "release_clear_stamp_ns", release_clear_stamp_);
        add(status, "fault_stamp_ns", fault_stamp_.load());
        add(status, "first_zero_stamp_ns", zero_stamp_.load());
        add(status, "x", observation_.pose.Pos().X());
        add(status, "y", observation_.pose.Pos().Y());
        add(status, "z", observation_.pose.Pos().Z());
        add(status, "roll", observation_.pose.Rot().Roll());
        add(status, "pitch", observation_.pose.Rot().Pitch());
        add(status, "yaw", observation_.pose.Rot().Yaw());
        for (std::size_t wheel = 0; wheel < joints_.size(); ++wheel) {
            const auto & sample = observation_.wheels[wheel];
            auto & joint = trace.status.emplace_back();
            joint.name = kNames[wheel];
            add(joint, "force_present", sample.force_present);
            add(joint, "force_nm", sample.force);
            add(joint, "velocity_command_present", sample.velocity_command);
            add(joint, "position_present", sample.position_present);
            add(joint, "velocity_present", sample.velocity_present);
            add(joint, "position_rad", sample.position);
            add(joint, "velocity_radps", sample.velocity);
            add(joint, "wrench_present", sample.wrench);
        }
        trace_->publish(trace);
        seen_physics_ = seen_physics_ || !paused;
        next_heartbeat_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(50);
    }

    bool discover(sim::EntityComponentManager & ecm)
    {
        if (base_ != sim::kNullEntity && ecm.HasEntity(base_)) {
            return true;
        }
        const sim::Model model(world_.ModelByName(ecm, "rusty"));
        if (!model.Valid(ecm)) {
            return false;
        }
        for (std::size_t wheel = 0; wheel < joints_.size(); ++wheel) {
            sim::Joint joint(model.JointByName(ecm, kNames[wheel]));
            if (!joint.Valid(ecm)) {
                return false;
            }
            joints_[wheel] = joint.Entity();
            joint.EnablePositionCheck(ecm);
            joint.EnableVelocityCheck(ecm);
            joint.EnableTransmittedWrenchCheck(ecm);
        }
        base_ = model.LinkByName(ecm, "base_link");
        return base_ != sim::kNullEntity;
    }

    void clear_commands(sim::EntityComponentManager & ecm)
    {
        for (const auto joint : joints_) {
            if (joint == sim::kNullEntity || !ecm.HasEntity(joint)) {
                continue;
            }
            ecm.SetComponentData<components::JointForceCmd>(joint, std::vector<double>{0.0});
            ecm.RemoveComponent<components::JointVelocityCmd>(joint);
        }
    }

    struct WheelObservation
    {
        double force{kNaN};
        double position{kNaN};
        double velocity{kNaN};
        bool force_present{};
        bool position_present{};
        bool velocity_present{};
        bool velocity_command{};
        bool wrench{};
    };
    struct Observation
    {
        int64_t stamp{};
        int64_t state_stamp{};
        uint64_t iteration{};
        gz::math::Pose3d pose;
        std::array<WheelObservation, 2> wheels;
        bool live{};
    } observation_;
    sim::World world_{sim::kNullEntity};
    sim::Entity base_{sim::kNullEntity};
    std::array<sim::Entity, 2> joints_{sim::kNullEntity, sim::kNullEntity};
    bool interlocked_{};
    bool seen_physics_{};
    std::chrono::steady_clock::time_point next_heartbeat_{};
    int64_t previous_stamp_{};
    int64_t release_clear_stamp_{};
    int64_t state_stamp_{};
    std::atomic<int64_t> fault_stamp_{};
    std::atomic<int64_t> zero_stamp_{};
    std::shared_ptr<rclcpp::Context> context_;
    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<DiagnosticArray>::SharedPtr trace_;
    rclcpp::Subscription<DiagnosticArray>::SharedPtr diag_;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
    std::thread subscription_thread_;
};
}  // namespace rusty_bringup

GZ_ADD_PLUGIN(rusty_bringup::GazeboBalanceProbe, gz::sim::System, gz::sim::ISystemConfigure,
    gz::sim::ISystemPreUpdate, gz::sim::ISystemPostUpdate, gz::sim::ISystemReset)
