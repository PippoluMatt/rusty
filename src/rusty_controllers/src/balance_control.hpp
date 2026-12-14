#ifndef RUSTY_CONTROLLERS__BALANCE_CONTROL_HPP_
#define RUSTY_CONTROLLERS__BALANCE_CONTROL_HPP_

#include <array>
#include <numbers>

namespace rusty_controllers
{
using Wheels = std::array<double, 2>;

constexpr double kUprightPitch = 5.0 * std::numbers::pi / 180.0;
constexpr double kUprightPitchRate = 0.25;
constexpr double kTiltCutoff = 35.0 * std::numbers::pi / 180.0;
constexpr double kWheelReferenceLimit = 1.0;
constexpr double kLongitudinalAccelerationLimit = 0.05;
constexpr double kYawAccelerationLimit = 0.30;

struct BalanceGains
{
    double sample_period{};
    double period_min{};
    double period_max{};
    double radius{};
    double track{};
    double equilibrium_pitch{};
    double yaw_inertia{};
    double longitudinal_ff{};
    double pitch_ff{};
    double yaw_ff{};
    std::array<double, 4> lqr{};
    Wheels effort_max{};
    std::array<double, 3> speed_pi{};
    std::array<double, 3> yaw_pi{};

    bool valid() const;
};

struct BalanceInput
{
    Wheels wheel_position{};
    Wheels wheel_velocity{};
    Wheels wheel_reference{};
    double pitch{};
    double pitch_rate{};
    double period{};
};

struct BalanceOutput
{
    Wheels references{};
    Wheels requested_effort{};
    Wheels effort{};
    double axle_position{};
    double speed{};
    double yaw_rate{};
    double pitch_reference{};
    double priority_effort{};
    double motion_scale{};
    bool saturated{};
    bool valid{};
};

class BalanceControl
{
public:
    void reset();
    BalanceOutput step(const BalanceGains & gains, const BalanceInput & input);

private:
    double position_reference_{};
    double previous_speed_{};
    double previous_yaw_rate_{};
    double speed_integral_{};
    double yaw_integral_{};
    bool initialized_{};
    bool inhibited_{};
};
}  // namespace rusty_controllers

#endif  // RUSTY_CONTROLLERS__BALANCE_CONTROL_HPP_
