// The planar quadrotor, and the full quadrotor held in its plane

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/control/quadrotor_flight_controller.h"
#include "bitsim/dynamics/motion_model.h"
#include "bitsim/dynamics/planar_quadrotor_dynamics.h"
#include "bitsim/dynamics/quadrotor_dynamics.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace
{

using bitsim::real_t;
using bitsim::RealColVec3d;
using bitsim::uint_t;
using bitsim::dynamics::PlanarQuadrotorDynamics;
using bitsim::dynamics::PlanarQuadrotorInput;
using bitsim::dynamics::PlanarQuadrotorState;
using bitsim::dynamics::QuadrotorDynamics;

static_assert(bitsim::dynamics::motion_model<PlanarQuadrotorDynamics, PlanarQuadrotorInput>);
using bitsim::dynamics::QuadrotorDynamicsConfig;
using bitsim::dynamics::QuadrotorLayout;
using namespace bitsim::dynamics::planar_quadrotor;

const real_t G = bitsim::consts::maths::G;
// fast enough for any thrust of the tests: the mixer then never clamps
const real_t MAX_ROTOR_SPEED = 1.0e5;

// The quadrotor of the quadrotor examples, with some drag
QuadrotorDynamicsConfig make_config(QuadrotorLayout layout = QuadrotorLayout::PLUS,
                                    real_t dt = 1.0e-3)
{
    QuadrotorDynamicsConfig config;
    config.dt = dt;
    config.mass = 0.468;
    config.l = 0.225;
    config.k_1 = 2.980e-6;
    config.k_2 = 1.140e-7;
    config.Jx = 4.856e-3;
    config.Jy = 4.856e-3;
    config.Jz = 8.801e-3;
    config.drag = 0.25;
    config.layout = layout;
    return config;
}

// A manoeuvre: the thrust goes up and down around the weight, the torque rolls it right and back
PlanarQuadrotorInput manoeuvre(const QuadrotorDynamicsConfig &config, real_t t)
{
    return PlanarQuadrotorInput(config.mass * G * (1.0 + 0.2 * std::sin(1.5 * t)),
                                6.0e-3 * std::cos(3.0 * t));
}

// How far apart two planar states are: the largest difference of their values
real_t apart(const PlanarQuadrotorState &a, const PlanarQuadrotorState &b)
{
    return (a - b).cwiseAbs().maxCoeff();
}

struct Flown
{
    PlanarQuadrotorState planar;
    PlanarQuadrotorState full; // the full model's state, in the plane
    real_t out_of_plane{0.0};  // the largest north position, pitch or yaw on the way
};

// The planar model and the full one flown with the same thrust and torque, from the same state,
// for duration with steps of dt. The input is held over periods of 10 ms, as a controller's, so
// that it is the same whatever the step
Flown fly_both(QuadrotorLayout layout, real_t dt, real_t duration)
{
    const auto config = make_config(layout, dt);
    PlanarQuadrotorState start;
    start << 1.0, -2.0, 0.1, 0.5, -0.3, 0.2;

    PlanarQuadrotorDynamics planar(config, start);
    auto state = bitsim::dynamics::to_quadrotor_state(start);
    QuadrotorDynamics full(config, state);

    Flown flown;
    const real_t period = 0.01;
    const auto steps = static_cast<uint_t>(std::lround(duration / dt));
    const auto steps_per_period = static_cast<uint_t>(std::lround(period / dt));
    for (uint_t k = 0; k < steps; ++k)
    {
        const auto u = manoeuvre(config, static_cast<real_t>(k / steps_per_period) * period);
        planar.step(u, dt);
        full.integrate(bitsim::control::quadrotor_mixer(
            config, u[THRUST], RealColVec3d(u[TORQUE], 0.0, 0.0), MAX_ROTOR_SPEED));
        flown.out_of_plane = std::max({flown.out_of_plane, std::abs(full.get_position()[0]),
                                       std::abs(full.theta()), std::abs(full.psi())});
    }
    flown.planar = planar.state();
    flown.full = bitsim::dynamics::to_planar_state(full);
    return flown;
}

} // namespace

TEST(TestPlanarQuadrotor, TheHoverInputHoldsItStill)
{
    const PlanarQuadrotorDynamics planar(make_config());
    PlanarQuadrotorState x = PlanarQuadrotorState::Zero();
    x[Y] = 3.0;
    x[Z] = -2.0;
    EXPECT_DOUBLE_EQ(planar.hover_input()[THRUST], 0.468 * G);
    EXPECT_LT(planar.derivative(x, planar.hover_input()).cwiseAbs().maxCoeff(), 1.0e-12);
}

TEST(TestPlanarQuadrotor, RolledRightItGoesEastAndMoreThrustClimbs)
{
    const auto config = make_config();
    PlanarQuadrotorState x = PlanarQuadrotorState::Zero();
    x[PHI] = 0.2;
    PlanarQuadrotorDynamics planar(config, x);
    for (int k = 0; k < 500; ++k)
    {
        planar.step(PlanarQuadrotorInput(1.2 * config.mass * G, 0.0), 1.0e-3);
    }
    EXPECT_GT(planar.state()[Y], 0.0);
    EXPECT_GT(planar.state()[Y_DOT], 0.0);
    // z points down: climbing is z going negative
    EXPECT_LT(planar.state()[Z], 0.0);
    // no torque, so the roll stays
    EXPECT_DOUBLE_EQ(planar.state()[PHI], 0.2);
}

TEST(TestPlanarQuadrotor, ATorqueRollsItAtTorqueOverJx)
{
    const auto config = make_config();
    const PlanarQuadrotorDynamics planar(config);
    const auto d = planar.derivative(PlanarQuadrotorState::Zero(), PlanarQuadrotorInput(0.0, 0.01));
    EXPECT_DOUBLE_EQ(d[PHI_DOT], 0.01 / config.Jx);
}

TEST(TestPlanarQuadrotor, TheDragHoldsItAtASteadySpeed)
{
    // tilted and holding its height, it speeds up east until the drag takes the thrust's push
    const auto config = make_config();
    const real_t phi = 0.1;
    PlanarQuadrotorState x = PlanarQuadrotorState::Zero();
    x[PHI] = phi;
    PlanarQuadrotorDynamics planar(config, x);
    const real_t thrust = config.mass * G / std::cos(phi);
    for (int k = 0; k < 30000; ++k)
    {
        planar.step(PlanarQuadrotorInput(thrust, 0.0), 1.0e-3);
    }
    EXPECT_NEAR(planar.state()[Y_DOT], thrust * std::sin(phi) / config.drag, 1.0e-6);
    EXPECT_NEAR(planar.state()[Z_DOT], 0.0, 1.0e-9);
}

TEST(TestPlanarQuadrotor, TheHoverModelIsTheDerivativeAtHover)
{
    const PlanarQuadrotorDynamics planar(make_config());
    const auto model = planar.hover_model();
    const auto u0 = planar.hover_input();
    const real_t h = 1.0e-6;
    for (int j = 0; j < 6; ++j)
    {
        PlanarQuadrotorState plus = PlanarQuadrotorState::Zero();
        PlanarQuadrotorState minus = PlanarQuadrotorState::Zero();
        plus[j] = h;
        minus[j] = -h;
        const PlanarQuadrotorState column =
            (planar.derivative(plus, u0) - planar.derivative(minus, u0)) / (2.0 * h);
        for (int i = 0; i < 6; ++i)
        {
            EXPECT_NEAR(model.A(i, j), column[i], 1.0e-6) << "A(" << i << ", " << j << ")";
        }
    }
    for (int j = 0; j < 2; ++j)
    {
        PlanarQuadrotorInput plus = u0;
        PlanarQuadrotorInput minus = u0;
        plus[j] += h;
        minus[j] -= h;
        const PlanarQuadrotorState column =
            (planar.derivative(PlanarQuadrotorState::Zero(), plus) -
             planar.derivative(PlanarQuadrotorState::Zero(), minus)) /
            (2.0 * h);
        for (int i = 0; i < 6; ++i)
        {
            EXPECT_NEAR(model.B(i, j), column[i], 1.0e-6) << "B(" << i << ", " << j << ")";
        }
    }
}

TEST(TestPlanarQuadrotor, AStateIsTheSameInTheFullModel)
{
    PlanarQuadrotorState x;
    x << 1.0, -2.0, 0.3, 0.5, -0.4, 0.2;
    auto state = bitsim::dynamics::to_quadrotor_state(x);
    const QuadrotorDynamics full(make_config(), state);
    EXPECT_LT(apart(bitsim::dynamics::to_planar_state(full), x), 1.0e-12);
    // the velocity in the body's axes has the same length
    EXPECT_NEAR(full.get_velocity().norm(), std::hypot(0.5, -0.4), 1.0e-12);
}

TEST(TestPlanarQuadrotor, ItRefusesAQuadrotorWithNoMass)
{
    auto config = make_config();
    config.mass = 0.0;
    EXPECT_THROW(PlanarQuadrotorDynamics{config}, std::invalid_argument);
}

// The full model started in the plane and flown with the planar model's thrust and torque, mixed
// into rotor speeds, stays in the plane and moves as the planar model does. The full model takes
// explicit steps, with an error that halves when the step does; the planar model's Runge-Kutta
// steps are all but exact at these steps
TEST(TestPlanarQuadrotor, TheFullModelInThePlaneMovesAsThePlanarModel)
{
    for (const auto layout : {QuadrotorLayout::PLUS, QuadrotorLayout::X})
    {
        const auto coarse = fly_both(layout, 1.0e-3, 2.0);
        const auto fine = fly_both(layout, 5.0e-4, 2.0);

        EXPECT_LT(coarse.out_of_plane, 1.0e-9);
        EXPECT_LT(fine.out_of_plane, 1.0e-9);
        // the planar model's own answer hardly depends on the step
        EXPECT_LT(apart(coarse.planar, fine.planar), 1.0e-9);

        const real_t e_coarse = apart(coarse.full, coarse.planar);
        const real_t e_fine = apart(fine.full, fine.planar);
        EXPECT_LT(e_coarse, 1.0e-2);
        // first order: halving the step halves the difference
        EXPECT_NEAR(e_fine / e_coarse, 0.5, 0.05);
    }
}
