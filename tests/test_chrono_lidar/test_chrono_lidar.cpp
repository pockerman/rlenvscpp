#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/rigid_bodies/chrono_robots/diff_drive_robot.h"
#include "bitsim/sensors/backends/lidar_backend_base.h"
#include "bitsim/sensors/backends/sim_lidar_backend.h"
#include "bitsim/sensors/lidar_sensor.h"
#include "bitsim/worlds/chrono_world.h"

#include <chrono/physics/ChBodyEasy.h>
#include <chrono/physics/ChSystemNSC.h>

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <functional>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <vector>

namespace
{

using bitsim::real_t;
using bitsim::uint_t;
using bitsim::sensors::LidarSensor;
using bitsim::sensors::backends::SIM_LidarBackend;
using bitsim::worlds::CHRONO_World;
using bitsim::sensors::backends::LidarBackendBase;

const real_t PI = bitsim::consts::maths::PI;

std::shared_ptr<chrono::ChBody> add_box(chrono::ChSystemNSC &system, const chrono::ChVector3d &size,
                                        const chrono::ChVector3d &position, bool collide)
{
    auto material = chrono_types::make_shared<chrono::ChContactMaterialNSC>();
    auto box = chrono_types::make_shared<chrono::ChBodyEasyBox>(size.x(), size.y(), size.z(),
                                                                1000.0, false, collide, material);
    box->SetPos(position);
    box->SetFixed(true);
    system.Add(box);
    return box;
}

// A room whose inner faces are at x = +-2.5 and y = +-1.5
void add_room(chrono::ChSystemNSC &system)
{
    add_box(system, {1.0, 6.0, 1.0}, {3.0, 0.0, 0.0}, true);
    add_box(system, {1.0, 6.0, 1.0}, {-3.0, 0.0, 0.0}, true);
    add_box(system, {8.0, 1.0, 1.0}, {0.0, 2.0, 0.0}, true);
    add_box(system, {8.0, 1.0, 1.0}, {0.0, -2.0, 0.0}, true);
}

struct Scene
{
    chrono::ChSystemNSC system;
    std::shared_ptr<chrono::ChBody> body;

    // The lidar's body is a small box that collides, so the rays start inside it
    Scene()
    {
        system.SetCollisionSystemType(chrono::ChCollisionSystem::Type::BULLET);
        system.SetGravitationalAcceleration(chrono::ChVector3d(0.0, 0.0, 0.0));
        body = add_box(system, {0.2, 0.2, 0.2}, {0.0, 0.0, 0.0}, true);
        world->add_body("body", body);
    }

    // The system as the world the lidar scans, with the lidar's body as "body"
    std::shared_ptr<CHRONO_World> world = std::make_shared<CHRONO_World>(&system);

    // The collision system is populated by the first step
    std::vector<real_t> scan(SIM_LidarBackend &backend)
    {
        system.DoStepDynamics(0.001);
        return backend.read_values();
    }
};

} // namespace

TEST(TestLidarGeometry, DefaultsAreThoseOfASmallSpinningLidar)
{
    SIM_LidarBackend lidar(std::make_shared<CHRONO_World>(), "body");
    EXPECT_EQ(lidar.n_beams(), 360u);
    EXPECT_TRUE(lidar.is_full_circle());
    EXPECT_DOUBLE_EQ(lidar.min_range(), 0.15);
    EXPECT_DOUBLE_EQ(lidar.max_range(), 12.0);
    EXPECT_DOUBLE_EQ(lidar.sampling_period(), 0.1);
    EXPECT_EQ(lidar.backend_type_str(), "SIMULATION");
    EXPECT_EQ(lidar.sensor_units(), "METERS");
}

TEST(TestLidarGeometry, AFullCircleStartsBehindAndDoesNotRepeatTheFirstBeam)
{
    SIM_LidarBackend lidar(std::make_shared<CHRONO_World>(), "body");
    lidar.set_scan(4, 2.0 * PI);
    EXPECT_DOUBLE_EQ(lidar.angle_min(), -PI);
    EXPECT_DOUBLE_EQ(lidar.angle_increment(), PI / 2.0);
    EXPECT_DOUBLE_EQ(lidar.angle(2), 0.0);
    EXPECT_DOUBLE_EQ(lidar.angle(3), PI / 2.0);
}

TEST(TestLidarGeometry, APartialFieldOfViewIncludesBothEnds)
{
    SIM_LidarBackend lidar(std::make_shared<CHRONO_World>(), "body");
    lidar.set_scan(5, PI / 2.0);
    lidar.set_yaw(PI / 2.0);
    EXPECT_FALSE(lidar.is_full_circle());
    EXPECT_DOUBLE_EQ(lidar.angle_min(), PI / 4.0);
    EXPECT_DOUBLE_EQ(lidar.angle_increment(), PI / 8.0);
    EXPECT_DOUBLE_EQ(lidar.angle(4), 3.0 * PI / 4.0);

    lidar.set_scan(1, PI / 2.0);
    EXPECT_DOUBLE_EQ(lidar.angle(0), PI / 2.0);
    EXPECT_DOUBLE_EQ(lidar.angle_increment(), 0.0);
}

TEST(TestLidarGeometry, RejectsImpossibleSettings)
{
    SIM_LidarBackend lidar(std::make_shared<CHRONO_World>(), "body");
    EXPECT_THROW(lidar.set_scan(0, PI), std::logic_error);
    EXPECT_THROW(lidar.set_scan(10, 0.0), std::logic_error);
    EXPECT_THROW(lidar.set_scan(10, 7.0), std::logic_error);
    EXPECT_THROW(lidar.set_range_limits(1.0, 0.5), std::logic_error);
    EXPECT_THROW(lidar.set_range_limits(-0.1, 5.0), std::logic_error);

    SIM_LidarBackend::errors_type errors;
    EXPECT_THROW(errors.read({{"dropout", 1.5}}), std::logic_error);
    EXPECT_THROW(errors.read({{"range_noise", -0.1}}), std::logic_error);
}

TEST(TestLidarGeometry, LoadsItsSettingsFromJson)
{
    const nlohmann::json j = {{"n_beams", 180},
                              {"field_of_view", 270.0},
                              {"yaw", 90.0},
                              {"min_range", 0.1},
                              {"max_range", 8.0},
                              {"update_rate", 5.0},
                              {"frame_pos", {0.1, 0.0, 0.2}},
                              {"range_noise", 0.02},
                              {"dropout", 0.1},
                              {"seed", 3}};
    SIM_LidarBackend lidar(std::make_shared<CHRONO_World>(), "body");
    lidar.load(j);
    EXPECT_EQ(lidar.n_beams(), 180u);
    EXPECT_NEAR(lidar.field_of_view(), 1.5 * PI, 1e-12);
    EXPECT_NEAR(lidar.yaw(), PI / 2.0, 1e-12);
    EXPECT_DOUBLE_EQ(lidar.min_range(), 0.1);
    EXPECT_DOUBLE_EQ(lidar.max_range(), 8.0);
    EXPECT_DOUBLE_EQ(lidar.sampling_period(), 0.2);
    EXPECT_DOUBLE_EQ(lidar.position()[2], 0.2);
    EXPECT_DOUBLE_EQ(lidar.errors().range_noise, 0.02);
    EXPECT_DOUBLE_EQ(lidar.errors().dropout, 0.1);
    EXPECT_EQ(lidar.errors().seed, 3u);
}

TEST(TestChronoLidar, ReadsTheWallsOfARoom)
{
    Scene scene;
    add_room(scene.system);
    SIM_LidarBackend lidar(scene.world, "body");
    lidar.set_scan(4, 2.0 * PI);

    // Behind, right, ahead, left
    const auto ranges = scene.scan(lidar);
    ASSERT_EQ(ranges.size(), 4u);
    EXPECT_NEAR(ranges[0], 2.5, 1e-3);
    EXPECT_NEAR(ranges[1], 1.5, 1e-3);
    EXPECT_NEAR(ranges[2], 2.5, 1e-3);
    EXPECT_NEAR(ranges[3], 1.5, 1e-3);
}

TEST(TestChronoLidar, ScansInTheFrameOfItsBody)
{
    Scene scene;
    add_room(scene.system);
    scene.body->SetRot(chrono::QuatFromAngleZ(PI / 6.0));
    SIM_LidarBackend lidar(scene.world, "body");
    lidar.set_scan(1, 2.0 * PI);

    // The beam ahead of the turned body meets the wall at x = 2.5 at a slant. Bullet's ray test
    // is exact on a face it meets square on, and within about a centimetre on a slanted one
    EXPECT_NEAR(scene.scan(lidar)[0], 2.5 / std::cos(PI / 6.0), 0.01);

    // Mounted 0.5 m ahead on the body, the lidar is that much nearer the wall
    lidar.set_position({0.5, 0.0, 0.0});
    EXPECT_NEAR(scene.scan(lidar)[0], 2.5 / std::cos(PI / 6.0) - 0.5, 0.01);
}

TEST(TestChronoLidar, HasNoReturnsBeforeTheFirstStep)
{
    Scene scene;
    add_room(scene.system);
    SIM_LidarBackend lidar(scene.world, "body");
    lidar.set_scan(4, 2.0 * PI);

    // Before the first step Chrono's collision system is empty: no beam has a valid return,
    // rather than every beam reading free space to max_range
    for (const real_t r : lidar.read_values())
    {
        EXPECT_DOUBLE_EQ(r, 0.0);
    }
    EXPECT_NEAR(scene.scan(lidar)[0], 2.5, 1e-3);
}

TEST(TestChronoLidar, ReadsMaxRangeWhenNothingIsInReach)
{
    Scene scene;
    add_room(scene.system);
    SIM_LidarBackend lidar(scene.world, "body");
    lidar.set_scan(4, 2.0 * PI);
    lidar.set_range_limits(0.15, 2.0);

    // The walls ahead and behind are beyond reach; those to the sides are not
    const auto ranges = scene.scan(lidar);
    EXPECT_DOUBLE_EQ(ranges[0], 2.0);
    EXPECT_NEAR(ranges[1], 1.5, 1e-3);
    EXPECT_DOUBLE_EQ(ranges[2], 2.0);
}

TEST(TestChronoLidar, ReadsZeroForAnObstacleCloserThanItsMinimumRange)
{
    Scene scene;
    add_room(scene.system);
    add_box(scene.system, {0.2, 0.2, 0.2}, {0.3, 0.0, 0.0}, true);
    SIM_LidarBackend lidar(scene.world, "body");
    lidar.set_scan(4, 2.0 * PI);
    lidar.set_range_limits(0.5, 12.0);

    const auto ranges = scene.scan(lidar);
    EXPECT_DOUBLE_EQ(ranges[2], 0.0);
    EXPECT_FALSE(lidar.is_valid(ranges[2]));
    EXPECT_TRUE(lidar.is_valid(ranges[0]));
}

TEST(TestChronoLidar, LostReturnsReadZeroButMissesStillReadMaxRange)
{
    Scene scene;
    add_box(scene.system, {1.0, 6.0, 1.0}, {3.0, 0.0, 0.0}, true);
    SIM_LidarBackend lidar(scene.world, "body");
    lidar.set_scan(4, 2.0 * PI);
    SIM_LidarBackend::errors_type errors;
    errors.dropout = 1.0;
    lidar.set_errors(errors);

    const auto ranges = scene.scan(lidar);
    EXPECT_DOUBLE_EQ(ranges[2], 0.0);
    EXPECT_DOUBLE_EQ(ranges[0], lidar.max_range());
}

TEST(TestChronoLidar, NoiseHasTheGivenSpreadAndRepeatsWithItsSeed)
{
    Scene scene;
    add_room(scene.system);
    SIM_LidarBackend lidar(scene.world, "body");
    lidar.set_scan(4, 2.0 * PI);
    SIM_LidarBackend::errors_type errors;
    errors.range_noise = 0.05;
    errors.seed = 11;
    lidar.set_errors(errors);

    scene.system.DoStepDynamics(0.001);
    std::vector<real_t> ahead;
    for (int i = 0; i < 2000; ++i)
    {
        ahead.push_back(lidar.read_values()[2]);
    }
    const real_t mean = std::accumulate(ahead.begin(), ahead.end(), 0.0) / ahead.size();
    real_t variance = 0.0;
    for (const real_t r : ahead)
    {
        variance += (r - mean) * (r - mean) / (ahead.size() - 1);
    }
    EXPECT_NEAR(mean, 2.5, 0.005);
    EXPECT_NEAR(std::sqrt(variance), 0.05, 0.005);

    // The same seed gives the same readings
    lidar.set_errors(errors);
    const auto first = lidar.read_values();
    lidar.set_errors(errors);
    EXPECT_EQ(lidar.read_values(), first);
}

TEST(TestLidarSensor, ReadsItsBackendAndKnowsItsBearings)
{
    Scene scene;
    add_room(scene.system);
    auto backend = std::make_shared<SIM_LidarBackend>(scene.world, "body");
    backend->set_scan(8, 2.0 * PI);

    LidarSensor lidar(backend, "lidar");
    EXPECT_TRUE(lidar.read_values().empty()); // not enabled yet
    lidar.init();
    scene.system.DoStepDynamics(0.001);
    const auto &ranges = lidar.read_values();
    ASSERT_EQ(ranges.size(), 8u);
    EXPECT_NEAR(ranges[4], 2.5, 1e-3);
    EXPECT_EQ(lidar.last_read_values(), ranges);

    const auto bearings = lidar.bearings();
    ASSERT_EQ(bearings.size(), 8u);
    EXPECT_DOUBLE_EQ(bearings[0], -PI);
    EXPECT_DOUBLE_EQ(bearings[6], PI / 2.0);
    EXPECT_EQ(lidar.sensor_type(), LidarSensor::SENSOR_TYPE);
}

TEST(TestLidarSensor, CreatesBackendsByTheirRobotFileNames)
{
    const auto world = std::make_shared<CHRONO_World>();
    EXPECT_EQ(LidarSensor::create("SIMULATION", "lidar", world, "body")->backend_type_str(),
              "SIMULATION");
    EXPECT_EQ(LidarBackendBase::create("CHRONO", world, "body")->backend_type_str(), "SIMULATION");
    EXPECT_THROW(LidarBackendBase::create("SIMULATION"), std::invalid_argument); // no world
    EXPECT_THROW(LidarBackendBase::create("MQTT"), std::runtime_error);
}

TEST(TestLidarOnTheRobot, TheRobotFileGivesTheRobotALidarAboveItsWheels)
{
    // Alone in the world, no beam strikes the robot itself: not its chassis, not its wheels
    auto empty_world = [](chrono::ChSystemNSC &) {};
    // A wall with its face 2 m ahead of the axle; the lidar is 0.2 m ahead of the axle
    auto wall_ahead = [](chrono::ChSystemNSC &system) {
        add_box(system, {1.0, 6.0, 2.0}, {2.5, 0.0, 0.0}, true);
    };

    std::vector<std::vector<real_t>> scans;
    for (const auto &build_world :
         std::vector<std::function<void(chrono::ChSystemNSC &)>>{empty_world, wall_ahead})
    {
        chrono::ChSystemNSC system;
        system.SetCollisionSystemType(chrono::ChCollisionSystem::Type::BULLET);
        system.SetGravitationalAcceleration(chrono::ChVector3d(0.0, 0.0, 0.0));
        build_world(system);

        bitsim::rb::bitsim_chrono::CHRONO_DiffDriveRobot robot;
        robot.load(std::filesystem::path(bitsim::consts::ROBOTS_DIR +
                                         "/bitsim_diff_drive_robot_lidar.json"));
        robot.set_world_pose(0.0, 0.0, 0.0);
        robot.add_to_sys(system);

        auto lidar = robot.get_lidar();
        ASSERT_NE(lidar, nullptr);
        EXPECT_EQ(lidar->n_beams(), 360u);
        EXPECT_DOUBLE_EQ(lidar->update_rate(), 10.0);
        EXPECT_EQ(robot.get_sensor_manager().get("Lidar"), lidar);

        // The collision system is populated by the first step
        system.DoStepDynamics(0.001);
        scans.push_back(lidar->read_values());
    }

    for (uint_t i = 0; i < scans[0].size(); ++i)
    {
        EXPECT_DOUBLE_EQ(scans[0][i], 12.0) << "beam " << i;
    }
    EXPECT_NEAR(scans[1][180], 1.8, 0.05);
}
