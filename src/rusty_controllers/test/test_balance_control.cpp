#include "balance_control.hpp"

#include <cmath>
#include <limits>

#include <gtest/gtest.h>

namespace rusty_controllers
{
namespace
{
const BalanceGains kGains{0.002, 0.0015, 0.0025, 0.05, 0.234, 0.0, 0.03,
    0.12, 0.18, 0.0128205128, {-1.0, -3.0, -2.0, -0.5}, {0.1, 0.12}, {1.0, 0.5, 2.0},
    {1.0, 0.5, 2.0}};

TEST(BalanceControl, PitchAndEncoderSigns)
{
    BalanceControl control;
    const auto output = control.step(kGains, {{0.5, 0.5}, {0.1, 0.1}, {}, 0.02, 0.2, 0.002});
    ASSERT_TRUE(output.valid);
    EXPECT_NEAR(output.axle_position, 0.026, 1e-12);
    EXPECT_NEAR(output.speed, 0.015, 1e-12);
    EXPECT_GT(output.effort[0], 0.0);
    EXPECT_DOUBLE_EQ(output.effort[0], output.effort[1]);
    control.reset();
    const auto reverse = control.step(kGains, {{-0.5, -0.5}, {-0.1, -0.1}, {}, -0.02, -0.2, 0.002});
    EXPECT_DOUBLE_EQ(reverse.effort[0], -output.effort[0]);
}

TEST(BalanceControl, YawDirectionAndSharedReferenceLimit)
{
    BalanceControl control;
    const auto output = control.step(kGains, {{}, {}, {-160.0, 160.0}, 0.0, 0.0, 0.002});
    EXPECT_EQ(output.references, (Wheels{-80.0, 80.0}));
    EXPECT_LT(output.effort[0], 0.0);
    EXPECT_GT(output.effort[1], 0.0);
    EXPECT_DOUBLE_EQ(output.effort[0], -output.effort[1]);
    control.reset();
    const auto unequal = control.step(kGains, {{}, {}, {80.0, 160.0}, 0.0, 0.0, 0.002});
    EXPECT_EQ(unequal.references, (Wheels{40.0, 80.0}));
}

TEST(BalanceControl, AllocationPreservesPriorityWithUnequalCaps)
{
    BalanceControl control;
    const auto output = control.step(kGains, {{}, {}, {-1.0, -1.0}, 0.06, 0.0, 0.002});
    EXPECT_TRUE(output.saturated);
    EXPECT_NEAR(output.priority_effort, 0.18, 1e-12);
    EXPECT_NEAR(output.effort[0], 0.10, 1e-12);
    EXPECT_NEAR(output.effort[1], 0.10, 1e-12);
    EXPECT_GT(output.requested_effort[0], output.effort[0]);
    EXPECT_GT(output.motion_scale, 0.0);
    EXPECT_LT(output.motion_scale, 1.0);
    control.reset();
    const auto capped = control.step(kGains, {{}, {}, {-1.0, -1.0}, 0.10, 0.0, 0.002});
    EXPECT_NEAR(capped.priority_effort, 0.20, 1e-12);
    EXPECT_DOUBLE_EQ(capped.motion_scale, 0.0);
    EXPECT_EQ(capped.effort, (Wheels{0.1, 0.1}));
}

TEST(BalanceControl, RecoversAfterSustainedSaturation)
{
    BalanceControl control;
    BalanceInput input{{}, {}, {0.4, -0.4}, 0.1, 0.0, 0.002};
    int saturated_updates = 0;
    for (int i = 0; i < 2500; ++i) {
        saturated_updates += control.step(kGains, input).motion_scale == 0.0;
    }
    ASSERT_GT(saturated_updates, 1000);
    input.pitch = 0.0;
    input.wheel_reference = {};
    BalanceOutput output;
    double yaw_rate = 0.0;
    for (int i = 0; i < 6000; ++i) {
        const double wheel_rate = yaw_rate * kGains.track / (2.0 * kGains.radius);
        input.wheel_velocity = {-wheel_rate, wheel_rate};
        output = control.step(kGains, input);
        yaw_rate += input.period * (output.effort[1] - output.effort[0]) / kGains.yaw_ff;
    }
    EXPECT_NEAR(yaw_rate, 0.0, 0.004);
    EXPECT_NEAR(output.effort[1] - output.effort[0], 0.0, 0.0001);
    EXPECT_DOUBLE_EQ(output.motion_scale, 1.0);
    control.reset();
    input.wheel_velocity = {};
    EXPECT_EQ(control.step(kGains, input).effort, Wheels{});
}

TEST(BalanceControl, InvalidInputAndTiltLatchUntilReset)
{
    BalanceControl control;
    BalanceInput input{{}, {}, {}, kTiltCutoff, 0.0, 0.002};
    EXPECT_EQ(control.step(kGains, input).effort, Wheels{});
    input.pitch = 0.02;
    EXPECT_FALSE(control.step(kGains, input).valid);
    control.reset();
    EXPECT_GT(control.step(kGains, input).effort[0], 0.0);
    input.wheel_velocity[1] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(control.step(kGains, input).effort, Wheels{});
    control.reset();
    input.wheel_velocity = {};
    input.period = 0.003;
    EXPECT_FALSE(control.step(kGains, input).valid);
}
}  // namespace
}  // namespace rusty_controllers
