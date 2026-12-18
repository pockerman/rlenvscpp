#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/geometry/pose.h"
#include "bitsim/sensors/camera_line_detection.h"
#include "bitsim/sensors/downward_camera.h"
#include "bitsim/sensors/pinhole_camera.h"

#include <gtest/gtest.h>
#include <opencv2/core.hpp>

#include <array>
#include <cmath>
#include <memory>
#include <stdexcept>

namespace
{

using bitsim::real_t;
using bitsim::RealColVec3d;
using bitsim::geometry::Pose;
using bitsim::sensors::DownwardCamera;
using bitsim::sensors::FloorImage;
using bitsim::sensors::PinholeCamera;

const auto PI = bitsim::consts::maths::PI;
const real_t DEG = PI / 180.0;

// A floor 6 m x 4 m, 1 cm per pixel, with a pattern that changes everywhere: any error in where
// a camera looks shows in its image
FloorImage patterned_floor()
{
    return FloorImage::draw(6.0, 4.0, 0.01,
                            [](real_t x, real_t y)
                            { return std::sin(7.0 * x + 3.0 * y) * std::cos(5.0 * y - 2.0 * x) > 0.2; });
}

// A camera whose image is as a DownwardCamera with the default Config sees: straight down, at a
// height where its 160 pixels cover 0.4 m, 0.35 m ahead of the axle
PinholeCamera::Config straight_down()
{
    auto c = PinholeCamera::Config();
    c.image_width = 160;
    c.image_height = 120;
    c.up = 0.5;
    c.field_of_view = 2.0 * std::atan(0.2 / c.up);
    c.forward = 0.35;
    c.tilt = 0.5 * PI;
    return c;
}

PinholeCamera::Config tilted(real_t tilt_degrees)
{
    auto c = PinholeCamera::Config();
    c.up = 0.2;
    c.forward = 0.1;
    c.tilt = tilt_degrees * DEG;
    c.field_of_view = 60.0 * DEG;
    return c;
}

// A dark line 4 cm wide along x through y = 0.05
FloorImage floor_with_line()
{
    return FloorImage::draw(6.0, 4.0, 0.005, [](real_t, real_t y) { return std::abs(y - 0.05) < 0.02; });
}

} // namespace

TEST(TestPinholeCamera, StraightDownItSeesWhatADownwardCameraSees)
{
    const auto floor = patterned_floor();
    const auto downward = DownwardCamera();
    const auto pinhole = PinholeCamera(straight_down());

    for (const auto &pose : {std::array<real_t, 3>{0.0, 0.0, 0.0},
                             std::array<real_t, 3>{0.7, -0.4, 0.6},
                             std::array<real_t, 3>{-1.2, 0.9, -2.5}})
    {
        const auto a = downward.view(floor, pose[0], pose[1], pose[2]);
        const auto b = pinhole.view(floor, Pose::planar(pose[0], pose[1], pose[2]));
        ASSERT_EQ(a.size(), b.size());
        // OpenCV interpolates at 1/32 of a pixel, and the affine and the perspective warp round
        // to it on their own: at the pattern's sharp edges a pixel may then differ by a step of
        // the interpolation. Almost all of them are the same
        const auto difference = cv::Mat(cv::abs(a - b) + cv::abs(b - a));
        auto worst = real_t{0.0};
        cv::minMaxLoc(difference, nullptr, &worst);
        const auto n_different = cv::countNonZero(difference > 2);
        EXPECT_LE(worst, 32.0) << "pose " << pose[0] << ", " << pose[1] << ", " << pose[2];
        EXPECT_LE(n_different, static_cast<int>(0.01 * difference.total()))
            << "pose " << pose[0] << ", " << pose[1] << ", " << pose[2];
    }

    for (const auto column : {0.0, 37.5, 159.0})
    {
        for (const auto row : {0.0, 60.0, 119.0})
        {
            const auto p = pinhole.model().floor_point(column, row, Pose());
            ASSERT_TRUE(p.has_value());
            const auto q = downward.to_robot(column, row);
            EXPECT_NEAR(p->x(), q[0], 1.0e-12);
            EXPECT_NEAR(p->y(), q[1], 1.0e-12);
        }
    }
}

TEST(TestPinholeCamera, WhereItSeesNoFloorItSeesTheSky)
{
    auto config = tilted(10.0);
    config.sky = 0.5;
    const auto camera = PinholeCamera(config);
    const auto floor = patterned_floor();

    // On the ground, the rows on or above the horizon are the sky; below, the floor's pattern shows
    const auto image = camera.view(floor, Pose());
    const auto horizon = 59.5 - camera.model().focal_length() * std::tan(config.tilt);
    for (auto r = 0; r <= static_cast<int>(std::floor(horizon)); ++r)
    {
        EXPECT_EQ(cv::countNonZero(image.row(r) != 128), 0) << "row " << r;
    }
    EXPECT_GT(cv::countNonZero(image.row(110) != 128), 0);

    // On a drone that rolls, the sky is where the floor mask says there is no floor
    const auto rolled =
        Pose::from_yaw_pitch_roll(RealColVec3d(0.5, 0.0, 1.5), 0.3, 0.0, 20.0 * DEG);
    const auto tilted_view = camera.view(floor, rolled);
    const auto mask = bitsim::sensors::floor_mask(camera.model(), rolled);
    EXPECT_GT(cv::countNonZero(mask), 0);
    EXPECT_LT(cv::countNonZero(mask), static_cast<int>(mask.total()));
    auto sky = cv::Mat();
    cv::bitwise_not(mask, sky);
    auto not_sky = cv::Mat();
    cv::bitwise_and(tilted_view != 128, sky, not_sky);
    EXPECT_EQ(cv::countNonZero(not_sky), 0);
    for (auto r = 0; r < mask.rows; r += 7)
    {
        for (auto c = 0; c < mask.cols; c += 7)
        {
            EXPECT_EQ(mask.at<uchar>(r, c) != 0,
                      camera.model().floor_point(c, r, rolled).has_value())
                << c << ", " << r;
        }
    }

    // Under the floor it sees only sky
    const auto underground = Pose{RealColVec3d(0.0, 0.0, -1.0), bitsim::RealMat3d::Identity()};
    EXPECT_EQ(cv::countNonZero(camera.view(floor, underground) != 128), 0);
}

TEST(TestPinholeCamera, FindsALineAheadOnTheGroundAndFromADrone)
{
    const auto floor = floor_with_line();
    const auto camera = PinholeCamera(tilted(35.0));
    const auto image = camera.view(floor, Pose());
    const auto points = bitsim::sensors::dark_line_points(image, camera.model(), Pose());
    ASSERT_GE(points.size(), 3u);
    for (const auto &p : points)
    {
        EXPECT_GT(p[0], 0.1);
        EXPECT_NEAR(p[1], 0.05, 0.01);
    }

    // From a drone 1 m up, rolled and pitched, the points are on the line in the world
    auto down = tilted(60.0);
    const auto drone_camera = PinholeCamera(down);
    const auto drone =
        Pose::from_yaw_pitch_roll(RealColVec3d(-0.5, 0.2, 1.0), -0.2, 5.0 * DEG, 8.0 * DEG);
    const auto from_above = drone_camera.view(floor, drone);
    const auto seen = bitsim::sensors::dark_line_points(from_above, drone_camera.model(), drone);
    ASSERT_GE(seen.size(), 3u);
    for (const auto &p : seen)
    {
        EXPECT_NEAR(p[1], 0.05, 0.02);
    }
}

TEST(TestPinholeCamera, IsReadAsASensor)
{
    auto camera = PinholeCamera(tilted(45.0), "Front");
    camera.init();
    EXPECT_EQ(camera.sensor_type(), PinholeCamera::SENSOR_TYPE);
    EXPECT_EQ(camera.last_read_values().size(), 160u * 120u);
    EXPECT_THROW(camera.read_values(), std::logic_error);

    camera.set_floor(std::make_shared<FloorImage>(patterned_floor()));
    EXPECT_THROW(camera.read_values(), std::logic_error);
    camera.set_pose([]() { return Pose::planar(0.5, 0.2, 1.0); });
    const auto &values = camera.read_values();
    ASSERT_EQ(values.size(), 160u * 120u);
    for (const auto v : values)
    {
        ASSERT_GE(v, 0.0);
        ASSERT_LE(v, 1.0);
    }
    EXPECT_EQ(camera.last_image().rows, 120);
}

TEST(TestPinholeCamera, ReadsItsConfigInDegreesAndChecksIt)
{
    auto config = PinholeCamera::Config();
    config.read(nlohmann::json{{"field_of_view", 90.0}, {"tilt", 30.0}, {"yaw", -15.0},
                               {"roll", 5.0}, {"up", 0.25}, {"image_width", 320}});
    EXPECT_NEAR(config.field_of_view, 0.5 * PI, 1.0e-12);
    EXPECT_NEAR(config.tilt, PI / 6.0, 1.0e-12);
    EXPECT_NEAR(config.yaw, -PI / 12.0, 1.0e-12);
    EXPECT_NEAR(config.roll, PI / 36.0, 1.0e-12);
    EXPECT_DOUBLE_EQ(config.up, 0.25);
    EXPECT_EQ(config.image_width, 320u);
    EXPECT_NEAR(PinholeCamera(config).model().focal_length(), 160.0, 1.0e-9);

    const auto bad = [](auto change)
    {
        auto c = tilted(30.0);
        change(c);
        return c;
    };
    EXPECT_THROW(PinholeCamera::validate_config(bad([](auto &c) { c.tilt = -2.0; })),
                 std::logic_error);
    EXPECT_THROW(PinholeCamera(bad([](auto &c) { c.tilt = 2.0; })), std::logic_error);
    EXPECT_THROW(PinholeCamera(bad([](auto &c) { c.field_of_view = PI; })), std::logic_error);
    EXPECT_THROW(PinholeCamera(bad([](auto &c) { c.image_width = 0; })), std::logic_error);
    EXPECT_THROW(PinholeCamera(bad([](auto &c) { c.sky = 1.5; })), std::logic_error);
    EXPECT_THROW(PinholeCamera(bad([](auto &c) { c.update_rate = 0.0; })), std::logic_error);
    EXPECT_NO_THROW(PinholeCamera(bad([](auto &c) { c.tilt = -0.3; })));
}
