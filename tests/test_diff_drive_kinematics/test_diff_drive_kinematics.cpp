#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/dynamics/diff_drive_kinematics.h"
#include "bitsim/dynamics/motion_model.h"
#include "bitsim/dynamics/system_state.h"
#include "bitsim/estimation/extended_kalman_filter.h"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <stdexcept>

namespace
{
using bitsim::real_t;
using bitsim::dynamics::DiffDriveKinematics;
using bitsim::dynamics::DiffDriveInput;
using bitsim::dynamics::SysState;

static_assert(bitsim::dynamics::motion_model<DiffDriveKinematics, DiffDriveInput>);
static_assert(bitsim::estimation::ekf_motion_model<DiffDriveKinematics>);

const real_t PI = bitsim::consts::maths::PI;
const real_t TOL = 1.0e-8;
const std::array<real_t, 2> NO_ERRORS{0.0, 0.0};

DiffDriveInput input(real_t v, real_t w, std::array<real_t, 2> errors = NO_ERRORS)
{
    return {v, w, errors};
}

// Drive for time at v and w, in steps of dt, and return where the robot ends up
SysState<3> drive(real_t v, real_t w, real_t time, real_t dt)
{
    DiffDriveKinematics robot;
    const int n = static_cast<int>(std::round(time / dt));
    for (int k = 0; k < n; ++k)
    {
        robot.step(input(v, w), dt);
    }
    return robot.state();
}

SysState<3> state(real_t x, real_t y, real_t theta)
{
    return DiffDriveKinematics::make_state(x, y, theta);
}
} // namespace

TEST(TestDiffDriveKinematics, StraightAhead)
{
    const auto robot = drive(0.5, 0.0, 2.0, 0.1);
    EXPECT_NEAR(robot[0], 1.0, 1.0e-12);
    EXPECT_NEAR(robot[1], 0.0, 1.0e-12);
    EXPECT_NEAR(robot[2], 0.0, 1.0e-12);
}

TEST(TestDiffDriveKinematics, AQuarterCircleIsExactWhateverTheStep)
{
    // 1 m/s turning at pi/2 rad/s: a circle of radius 2/pi, a quarter of it in a second
    const real_t R = 2.0 / PI;
    for (const real_t dt : {1.0, 0.1, 0.01})
    {
        const auto robot = drive(1.0, PI / 2.0, 1.0, dt);
        EXPECT_NEAR(robot[0], R, 1.0e-9) << "dt = " << dt;
        EXPECT_NEAR(robot[1], R, 1.0e-9) << "dt = " << dt;
        EXPECT_NEAR(robot[2], PI / 2.0, 1.0e-9) << "dt = " << dt;
    }
}

TEST(TestDiffDriveKinematics, AFullCircleComesBackWithTheHeadingWrapped)
{
    const auto robot = drive(1.0, -PI / 2.0, 4.0, 0.01);
    EXPECT_NEAR(robot[0], 0.0, 1.0e-9);
    EXPECT_NEAR(robot[1], 0.0, 1.0e-9);
    EXPECT_NEAR(std::sin(robot[2]), 0.0, 1.0e-9);
    EXPECT_LE(std::abs(robot[2]), PI + 1.0e-12);

    // Half way round, turning to the right, it is 2R to the right of where it started
    const auto half = drive(1.0, -PI / 2.0, 2.0, 0.01);
    EXPECT_NEAR(half[1], -4.0 / PI, 1.0e-9);
    EXPECT_NEAR(std::abs(half[2]), PI, 1.0e-9);
}

TEST(TestDiffDriveKinematics, JacobiansMatchFiniteDifferences)
{
    const real_t dt = 0.1;
    const real_t h = 1.0e-6;
    for (const real_t w : {0.0, 0.8})
    {
        const std::array<real_t, 2> errors{0.01, -0.02};
        const auto s0 = state(1.0, -0.5, 0.7);

        // the Jacobians of a step are those at the state before it
        DiffDriveKinematics robot(dt, s0);
        robot.evaluate(input(0.6, w, errors));
        const auto F = robot.get_matrix("F");
        const auto L = robot.get_matrix("L");

        const auto step = [&](const SysState<3> &s, const std::array<real_t, 2> &e)
        { return DiffDriveKinematics::arc_step(s, input(0.6, w, e), dt, TOL); };

        for (int j = 0; j < 3; ++j)
        {
            auto plus = s0;
            auto minus = s0;
            plus[j] += h;
            minus[j] -= h;
            const auto a = step(plus, errors);
            const auto b = step(minus, errors);
            for (int i = 0; i < 3; ++i)
            {
                EXPECT_NEAR(F(i, j), (a[i] - b[i]) / (2 * h), 1.0e-6)
                    << "F(" << i << ", " << j << ") with w = " << w;
            }
        }
        for (int j = 0; j < 2; ++j)
        {
            auto plus = errors;
            auto minus = errors;
            plus[j] += h;
            minus[j] -= h;
            const auto a = step(s0, plus);
            const auto b = step(s0, minus);
            for (int i = 0; i < 3; ++i)
            {
                EXPECT_NEAR(L(i, j), (a[i] - b[i]) / (2 * h), 1.0e-6)
                    << "L(" << i << ", " << j << ") with w = " << w;
            }
        }
    }
}

TEST(TestDiffDriveKinematics, KeepsTheTimeTheSpeedsAndTheNames)
{
    DiffDriveKinematics robot(0.1);
    robot.evaluate(input(0.5, 0.2));
    robot.step(input(0.4, 0.1), 0.05);
    EXPECT_NEAR(robot.time(), 0.15, 1.0e-12);
    EXPECT_DOUBLE_EQ(robot.velocity(), 0.4);
    EXPECT_DOUBLE_EQ(robot.angular_velocity(), 0.1);
    EXPECT_DOUBLE_EQ(robot.get_state_property("X"), robot.x());
    EXPECT_DOUBLE_EQ(robot.get_state_property("Theta"), robot.theta());
    EXPECT_THROW(robot.get_matrix("H"), std::invalid_argument);
}

TEST(TestDiffDriveKinematics, EulerStepMovesAlongTheHeadingThenTurns)
{
    const auto s = DiffDriveKinematics::euler_step(state(1.0, 2.0, PI / 2.0), input(2.0, 1.0), 0.5);
    EXPECT_NEAR(s[0], 1.0, 1.0e-12);
    EXPECT_NEAR(s[1], 3.0, 1.0e-12);
    EXPECT_NEAR(s[2], PI / 2.0 + 0.5, 1.0e-12);
}

TEST(TestDiffDriveKinematics, WheelSpeedsGiveTheSpeedAndTheTurn)
{
    // wheels of radius 0.05 m, 0.2 m apart: the right one faster turns the robot left
    const auto u = DiffDriveKinematics::from_wheel_speeds(12.0, 8.0, 0.05, 0.2);
    EXPECT_NEAR(u.v, 0.5, 1.0e-12);
    EXPECT_NEAR(u.w, 1.0, 1.0e-12);

    // and back
    const auto wheels = DiffDriveKinematics::to_wheel_speeds(u.v, u.w, 0.05, 0.2);
    EXPECT_NEAR(wheels.right, 12.0, 1.0e-12);
    EXPECT_NEAR(wheels.left, 8.0, 1.0e-12);

    // turning on the spot, the wheels turn at the same speed either way
    const auto spin = DiffDriveKinematics::to_wheel_speeds(0.0, 2.0, 0.05, 0.2);
    EXPECT_NEAR(spin.right, 4.0, 1.0e-12);
    EXPECT_NEAR(spin.left, -4.0, 1.0e-12);
}
