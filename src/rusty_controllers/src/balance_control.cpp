#include "balance_control.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

namespace rusty_controllers
{
namespace
{
constexpr double kLeanLimit = 6.0 * std::numbers::pi / 180.0;
constexpr double kPositionErrorLimit = 0.05;

bool finite(double value) { return std::isfinite(value); }
bool positive(double value) { return finite(value) && value > 0.0; }

double symmetric_limit(double value, double limit)
{
    return std::clamp(value, -limit, limit);
}

double available_scale(double base, double increment, double limit)
{
    if (increment == 0.0) {
        return 1.0;
    }
    return (limit - std::copysign(1.0, increment) * base) / std::abs(increment);
}

void integrate(double & integral, const std::array<double, 3> & pi, double error,
    double achieved, double raw, double limit, double dt)
{
    integral = symmetric_limit(integral + dt * (pi[1] * error + pi[2] * (achieved - raw)), limit);
}
}  // namespace

bool BalanceGains::valid() const
{
    return positive(period_min) && positive(sample_period) && positive(period_max) &&
        period_min <= sample_period && sample_period <= period_max &&
        positive(radius) && positive(track) && finite(equilibrium_pitch) &&
        std::abs(equilibrium_pitch) < kUprightPitch && positive(yaw_inertia) &&
        positive(longitudinal_ff) && positive(pitch_ff) && positive(yaw_ff) &&
        std::all_of(lqr.begin(), lqr.end(), finite) &&
        std::any_of(lqr.begin(), lqr.end(), [](double k) { return k != 0.0; }) &&
        std::all_of(effort_max.begin(), effort_max.end(), positive) &&
        std::all_of(speed_pi.begin(), speed_pi.end(), positive) &&
        std::all_of(yaw_pi.begin(), yaw_pi.end(), positive);
}

void BalanceControl::reset()
{
    *this = {};
}

BalanceOutput BalanceControl::step(const BalanceGains & gains, const BalanceInput & input)
{
    if (inhibited_ || !finite(input.pitch) || std::abs(input.pitch) >= kTiltCutoff ||
        !finite(input.pitch_rate) || !finite(input.period) || input.period < gains.period_min ||
        input.period > gains.period_max ||
        !std::all_of(input.wheel_position.begin(), input.wheel_position.end(), finite) ||
        !std::all_of(input.wheel_velocity.begin(), input.wheel_velocity.end(), finite) ||
        !std::all_of(input.wheel_reference.begin(), input.wheel_reference.end(), finite))
    {
        inhibited_ = true;
        return {};
    }

    BalanceOutput output;
    const auto & [left, right] = input.wheel_reference;
    const double peak = std::max(std::abs(left), std::abs(right));
    const double divisor = std::max(1.0, peak / kWheelReferenceLimit);
    output.references = {left / divisor, right / divisor};
    const auto & [ref_left, ref_right] = output.references;
    const double speed_reference = gains.radius * std::midpoint(ref_left, ref_right);
    const double yaw_reference = gains.radius * (ref_right - ref_left) / gains.track;
    const double pitch = input.pitch - gains.equilibrium_pitch;
    // Relative encoder angle plus body pitch gives absolute wheel rotation about +Y.
    output.axle_position = gains.radius *
        (std::midpoint(input.wheel_position[0], input.wheel_position[1]) + pitch);
    output.speed = gains.radius *
        (std::midpoint(input.wheel_velocity[0], input.wheel_velocity[1]) + input.pitch_rate);
    output.yaw_rate = gains.radius * (input.wheel_velocity[1] - input.wheel_velocity[0]) / gains.track;

    if (!initialized_) {
        position_reference_ = output.axle_position;
        initialized_ = true;
    }
    const double dt = input.period;
    position_reference_ = std::clamp(position_reference_ + dt * speed_reference,
        output.axle_position - kPositionErrorLimit, output.axle_position + kPositionErrorLimit);
    const double speed_error = speed_reference - output.speed;
    const double yaw_error = yaw_reference - output.yaw_rate;
    const double raw_long = (speed_reference - previous_speed_) / dt +
        gains.speed_pi[0] * speed_error + speed_integral_;
    const double raw_yaw = (yaw_reference - previous_yaw_rate_) / dt +
        gains.yaw_pi[0] * yaw_error + yaw_integral_;
    previous_speed_ = speed_reference;
    previous_yaw_rate_ = yaw_reference;

    const double acceleration = symmetric_limit(raw_long,
        std::min(kLongitudinalAccelerationLimit, kLeanLimit / gains.pitch_ff));
    const double yaw_acceleration = symmetric_limit(raw_yaw, kYawAccelerationLimit);
    output.pitch_reference = gains.pitch_ff * acceleration;
    const auto & [kx, kp, kv, kd] = gains.lqr;
    // Keep the speed error out of the reserved balance priority so a nonzero
    // reference does not saturate the priority term before it cancels in motion.
    const double priority = -(kp * pitch + kd * input.pitch_rate);
    const double base = symmetric_limit(priority / 2.0,
        std::min(gains.effort_max[0], gains.effort_max[1]));
    output.priority_effort = 2.0 * base;
    const double motion = -(kx * (output.axle_position - position_reference_)) +
        kp * output.pitch_reference + kv * (speed_reference - output.speed) +
        gains.longitudinal_ff * acceleration;
    const double yaw = gains.yaw_ff * yaw_acceleration;
    const Wheels increment{(motion - yaw) / 2.0, (motion + yaw) / 2.0};
    output.motion_scale = std::clamp(std::min(
        available_scale(base, increment[0], gains.effort_max[0]),
        available_scale(base, increment[1], gains.effort_max[1])), 0.0, 1.0);
    for (std::size_t wheel = 0; wheel < increment.size(); ++wheel) {
        output.requested_effort[wheel] = priority / 2.0 + increment[wheel];
        output.effort[wheel] = symmetric_limit(base + output.motion_scale * increment[wheel],
            gains.effort_max[wheel]);
    }
    output.saturated = output.motion_scale < 1.0 || output.priority_effort != priority;
    output.valid = finite(output.axle_position) && finite(output.speed) && finite(output.yaw_rate) &&
        finite(raw_long) && finite(raw_yaw) && std::all_of(output.effort.begin(), output.effort.end(), finite) &&
        std::all_of(output.requested_effort.begin(), output.requested_effort.end(), finite);
    if (!output.valid) {
        inhibited_ = true;
        return {};
    }
    integrate(speed_integral_, gains.speed_pi, speed_error, output.motion_scale * acceleration,
        raw_long, kLongitudinalAccelerationLimit, dt);
    integrate(yaw_integral_, gains.yaw_pi, yaw_error, output.motion_scale * yaw_acceleration,
        raw_yaw, kYawAccelerationLimit, dt);
    return output;
}
}  // namespace rusty_controllers
