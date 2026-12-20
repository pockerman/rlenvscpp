// The simulated sensors on a world of their own, without Chrono: a rectangular room whose walls
// the rays strike, a floor, and bodies whose state the test sets
#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/geometry/pose.h"
#include "bitsim/sensors/backends/sim_imu_backend.h"
#include "bitsim/sensors/backends/sim_infrared_backend.h"
#include "bitsim/sensors/backends/sim_lidar_backend.h"
#include "bitsim/sensors/backends/sim_ultrasound_backend.h"
#include "bitsim/worlds/world_base.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

namespace
{
using bitsim::real_t;
using bitsim::RealColVec3d;
using bitsim::uint_t;
using bitsim::geometry::Pose;
using bitsim::sensors::backends::SIM_IMUBackend;
using bitsim::sensors::backends::SIM_InfraredBackend;
using bitsim::sensors::backends::SIM_LidarBackend;
using bitsim::sensors::backends::SIM_UltrasonicBackend;
using bitsim::worlds::BodyState;
using bitsim::worlds::RayHit;
using bitsim::worlds::WorldBase;

const real_t PI = bitsim::consts::maths::PI;
const real_t G = bitsim::consts::maths::G;

// The inside of the rectangle [x0, x1] x [y0, y1]: a ray strikes the wall it leaves through
class Room final : public WorldBase
{
  public:
    Room(real_t x0, real_t y0, real_t x1, real_t y1) : x0_(x0), y0_(y0), x1_(x1), y1_(y1) {}

    std::map<std::string, BodyState> bodies;
    Floor floor;
    bool ready{true};

    BodyState body_state(const std::string &name) const override { return bodies.at(name); }

    RayHit ray_cast(const RealColVec3d &s, const RealColVec3d &d, real_t max_distance,
                    const std::string &) const override
    {
        auto t = std::numeric_limits<real_t>::infinity();
        if (d.x() > 0.0)
            t = std::min(t, (x1_ - s.x()) / d.x());
        if (d.x() < 0.0)
            t = std::min(t, (x0_ - s.x()) / d.x());
        if (d.y() > 0.0)
            t = std::min(t, (y1_ - s.y()) / d.y());
        if (d.y() < 0.0)
            t = std::min(t, (y0_ - s.y()) / d.y());
        return t > max_distance ? RayHit{false, max_distance} : RayHit{true, t};
    }

    real_t floor_reflectance(real_t x, real_t y) const override
    {
        return floor ? floor(x, y) : WorldBase::floor_reflectance(x, y);
    }

    bool is_ready() const override { return ready; }

  private:
    real_t x0_, y0_, x1_, y1_;
};

BodyState at(real_t x, real_t y, real_t yaw)
{
    BodyState state;
    state.pose = Pose::planar(x, y, yaw);
    return state;
}

std::shared_ptr<Room> room_with_body(real_t x, real_t y, real_t yaw)
{
    auto room = std::make_shared<Room>(0.0, 0.0, 10.0, 10.0);
    room->bodies["robot"] = at(x, y, yaw);
    return room;
}

} // namespace

TEST(TestSimIMU, ReadsGravityAtRestAndTheRateOfTurn)
{
    auto room = room_with_body(1.0, 2.0, 0.7);
    SIM_IMUBackend imu(room, "robot");
    auto values = imu.read_values();
    ASSERT_EQ(values.size(), 6u);
    EXPECT_NEAR(values[0], 0.0, 1e-12);
    EXPECT_NEAR(values[1], 0.0, 1e-12);
    EXPECT_NEAR(values[2], G, 1e-12);

    // Turning at 2 rad/s, an IMU 0.1 m ahead of the centre feels the centripetal acceleration
    room->bodies["robot"].angular_velocity = RealColVec3d(0.0, 0.0, 2.0);
    imu.set_position({0.1, 0.0, 0.0});
    values = imu.read_values();
    EXPECT_NEAR(values[0], -0.4, 1e-12);
    EXPECT_NEAR(values[1], 0.0, 1e-12);
    EXPECT_NEAR(values[5], 2.0, 1e-12);
}

TEST(TestSimIMU, AddsItsBiasAndRepeatableNoiseFromItsSeed)
{
    auto room = room_with_body(0.0, 0.0, 0.0);
    SIM_IMUBackend::errors_type errors;
    errors.gyro_bias = {0.0, 0.0, 0.01};
    errors.gyro_noise = 0.002;
    errors.seed = 3;

    auto rates = [&](uint_t seed) {
        errors.seed = seed;
        SIM_IMUBackend imu(room, "robot");
        imu.set_errors(errors);
        std::vector<real_t> r;
        for (int i = 0; i < 2000; ++i)
        {
            r.push_back(imu.read_values()[5]);
        }
        return r;
    };
    const auto first = rates(3);
    EXPECT_EQ(first, rates(3));
    EXPECT_NE(first, rates(4));
    real_t mean = 0.0;
    for (const auto r : first)
    {
        mean += r / first.size();
    }
    EXPECT_NEAR(mean, 0.01, 3e-4);

    errors.gyro_noise = -1.0;
    SIM_IMUBackend imu(room, "robot");
    EXPECT_THROW(imu.set_errors(errors), std::logic_error);
}

TEST(TestSimLidar, MeasuresTheWallsOfARoom)
{
    auto room = room_with_body(5.0, 5.0, 0.3);
    SIM_LidarBackend lidar(room, "robot");
    lidar.set_scan(16, 2.0 * PI);
    lidar.set_range_limits(0.1, 20.0);
    const auto ranges = lidar.read_values();
    ASSERT_EQ(ranges.size(), 16u);
    for (uint_t i = 0; i < 16; ++i)
    {
        // From the centre of a square, the walls 5 m away along the axes
        const auto a = lidar.angle(i) + 0.3;
        const auto expected = 5.0 / std::max(std::abs(std::cos(a)), std::abs(std::sin(a)));
        EXPECT_NEAR(ranges[i], expected, 1e-9) << "beam " << i;
    }
}

TEST(TestSimLidar, ReadsMaxRangeOnAMissZeroForNoReturnAndZeroBeforeTheWorldIsReady)
{
    auto room = room_with_body(7.0, 5.0, 0.0); // the wall at x = 10 is 3 m ahead
    SIM_LidarBackend lidar(room, "robot");
    lidar.set_scan(1, 0.1);
    lidar.set_range_limits(0.5, 2.0);
    EXPECT_DOUBLE_EQ(lidar.read_values()[0], 2.0);
    lidar.set_range_limits(3.5, 10.0);
    EXPECT_DOUBLE_EQ(lidar.read_values()[0], 0.0);
    lidar.set_range_limits(0.5, 10.0);
    EXPECT_NEAR(lidar.read_values()[0], 3.0, 1e-12);

    SIM_LidarBackend::errors_type errors;
    errors.dropout = 1.0;
    lidar.set_errors(errors);
    EXPECT_DOUBLE_EQ(lidar.read_values()[0], 0.0);
    errors.dropout = 1.5;
    EXPECT_THROW(lidar.set_errors(errors), std::logic_error);

    room->ready = false;
    errors.dropout = 0.0;
    lidar.set_errors(errors);
    EXPECT_DOUBLE_EQ(lidar.read_values()[0], 0.0);
}

TEST(TestSimUltrasonic, HearsTheNearestEchoInItsCone)
{
    auto room = room_with_body(8.0, 5.0, 0.0);
    SIM_UltrasonicBackend sonar(room, "robot");
    sonar.set_max_distance(4.0);
    sonar.set_min_distance(0.02);
    sonar.set_beam(30.0 * PI / 180.0, 5);
    sonar.set_position({0.2, 0.0, 0.05});
    EXPECT_NEAR(sonar.read_values()[0], 1.8, 1e-12); // the wall at x = 10, straight ahead

    // Looking back: the wall at x = 0 is out of reach
    sonar.set_position({-0.2, 0.0, 0.05});
    sonar.set_yaw(PI);
    EXPECT_DOUBLE_EQ(sonar.read_values()[0], 4.0);

    EXPECT_THROW(sonar.set_beam(-1.0, 3), std::logic_error);
    EXPECT_THROW(sonar.set_beam(0.1, 0), std::logic_error);
}

TEST(TestSimInfrared, ReadsTheFloorUnderEachElement)
{
    auto room = room_with_body(1.8, 0.0, 0.0);
    room->floor = [](real_t x, real_t) { return (x > 2.0 && x < 2.1) ? 0.05 : 0.95; };
    SIM_InfraredBackend infrared(room, "robot");
    infrared.set_elements({{0.25, 0.04, -0.06}, {0.25, 0.0, -0.06}, {0.1, -0.04, -0.06}});
    const auto values = infrared.read_values();
    ASSERT_EQ(values.size(), 3u);
    EXPECT_DOUBLE_EQ(values[0], 0.05);
    EXPECT_DOUBLE_EQ(values[1], 0.05);
    EXPECT_DOUBLE_EQ(values[2], 0.95);
}

TEST(TestSimSensors, NeedAWorldWithTheirBody)
{
    EXPECT_THROW(SIM_IMUBackend(nullptr, "robot"), std::invalid_argument);
    EXPECT_THROW(SIM_LidarBackend(nullptr, "robot"), std::invalid_argument);
    EXPECT_THROW(SIM_UltrasonicBackend(nullptr, "robot"), std::invalid_argument);
    EXPECT_THROW(SIM_InfraredBackend(nullptr, "robot"), std::invalid_argument);

    auto room = room_with_body(1.0, 1.0, 0.0);
    SIM_IMUBackend imu(room, "elsewhere");
    EXPECT_THROW(imu.read_values(), std::out_of_range);
    EXPECT_EQ(imu.mount().body_name(), "elsewhere");

    static_assert(std::is_same_v<SIM_UltrasonicBackend::errors_type, bitsim::Null>);
    static_assert(std::is_same_v<SIM_InfraredBackend::errors_type, bitsim::Null>);
}
