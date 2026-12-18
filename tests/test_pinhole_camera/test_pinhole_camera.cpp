#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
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
using bitsim::sensors::DownwardCamera;
using bitsim::sensors::FloorImage;
using bitsim::sensors::PinholeCamera;

const real_t PI = bitsim::consts::maths::PI;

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
    PinholeCamera::Config c;
    c.image_width = 160;
    c.image_height = 120;
    c.height = 0.5;
    c.field_of_view = 2.0 * std::atan(0.2 / c.height);
    c.forward = 0.35;
    c.tilt = 0.5 * PI;
    return c;
}

PinholeCamera::Config tilted(real_t tilt_degrees)
{
    PinholeCamera::Config c;
    c.height = 0.2;
    c.forward = 0.1;
    c.tilt = tilt_degrees * PI / 180.0;
    c.field_of_view = 60.0 * PI / 180.0;
    return c;
}

} // namespace

TEST(TestPinholeCamera, StraightDownItSeesWhatADownwardCameraSees)
{
    const auto floor = patterned_floor();
    const DownwardCamera downward;
    const PinholeCamera pinhole(straight_down());

    for (const auto &pose : {std::array<real_t, 3>{0.0, 0.0, 0.0},
                             std::array<real_t, 3>{0.7, -0.4, 0.6},
                             std::array<real_t, 3>{-1.2, 0.9, -2.5}})
    {
        const cv::Mat a = downward.view(floor, pose[0], pose[1], pose[2]);
        const cv::Mat b = pinhole.view(floor, pose[0], pose[1], pose[2]);
        ASSERT_EQ(a.size(), b.size());
        // OpenCV interpolates at 1/32 of a pixel, and the affine and the perspective warp round
        // to it on their own: at the pattern's sharp edges a pixel may then differ by a step of
        // the interpolation. Almost all of them are the same
        const cv::Mat difference = cv::abs(a - b) + cv::abs(b - a);
        double worst = 0.0;
        cv::minMaxLoc(difference, nullptr, &worst);
        const auto n_different = cv::countNonZero(difference > 2);
        EXPECT_LE(worst, 32.0) << "pose " << pose[0] << ", " << pose[1] << ", " << pose[2];
        EXPECT_LE(n_different, static_cast<int>(0.01 * difference.total()))
            << "pose " << pose[0] << ", " << pose[1] << ", " << pose[2];
    }

    for (const real_t column : {0.0, 37.5, 159.0})
    {
        for (const real_t row : {0.0, 60.0, 119.0})
        {
            const auto p = pinhole.to_robot(column, row);
            ASSERT_TRUE(p.has_value());
            const auto q = downward.to_robot(column, row);
            EXPECT_NEAR((*p)[0], q[0], 1.0e-12);
            EXPECT_NEAR((*p)[1], q[1], 1.0e-12);
        }
    }
    EXPECT_TRUE(std::isinf(pinhole.horizon_row()));
}

TEST(TestPinholeCamera, PixelsAndFloorPointsGoBothWays)
{
    for (const real_t tilt : {15.0, 40.0, 90.0})
    {
        auto config = tilted(tilt);
        config.yaw = 0.3;
        config.left = -0.05;
        const PinholeCamera camera(config);
        for (const real_t column : {0.0, 80.0, 159.0})
        {
            for (const real_t row : {70.0, 100.0, 119.0})
            {
                const auto p = camera.to_robot(column, row);
                ASSERT_TRUE(p.has_value()) << "tilt " << tilt << ", row " << row;
                const auto pixel = camera.to_pixel((*p)[0], (*p)[1]);
                ASSERT_TRUE(pixel.has_value());
                EXPECT_NEAR((*pixel)[0], column, 1.0e-9);
                EXPECT_NEAR((*pixel)[1], row, 1.0e-9);
            }
        }
    }
}

TEST(TestPinholeCamera, TheMiddleOfTheImageLooksWhereTheTiltPoints)
{
    // At height h tilted t below the horizontal, the optical axis meets the floor h / tan(t)
    // ahead of the camera
    const auto config = tilted(30.0);
    const PinholeCamera camera(config);
    const auto p = camera.to_robot(79.5, 59.5);
    ASSERT_TRUE(p.has_value());
    EXPECT_NEAR((*p)[0], config.forward + config.height / std::tan(config.tilt), 1.0e-12);
    EXPECT_NEAR((*p)[1], 0.0, 1.0e-12);

    // Turned to the left, it looks to the left
    auto turned = config;
    turned.yaw = 0.5 * PI;
    const auto q = PinholeCamera(turned).to_robot(79.5, 59.5);
    ASSERT_TRUE(q.has_value());
    EXPECT_NEAR((*q)[0], config.forward, 1.0e-12);
    EXPECT_NEAR((*q)[1], config.height / std::tan(config.tilt), 1.0e-12);

    // Further up the image is further away; the left of the image is the robot's left
    const auto far = camera.to_robot(79.5, 40.0);
    const auto left = camera.to_robot(10.0, 59.5);
    ASSERT_TRUE(far && left);
    EXPECT_GT((*far)[0], (*p)[0]);
    EXPECT_GT((*left)[1], 0.0);
}

TEST(TestPinholeCamera, AboveTheHorizonItSeesTheSky)
{
    // Looking straight ahead the horizon is the middle of the image
    const PinholeCamera level(tilted(0.0));
    EXPECT_NEAR(level.horizon_row(), 59.5, 1.0e-12);
    EXPECT_FALSE(level.to_robot(80.0, 50.0).has_value());
    EXPECT_TRUE(level.to_robot(80.0, 70.0).has_value());
    // A point behind the camera is in no pixel
    EXPECT_FALSE(level.to_pixel(-1.0, 0.0).has_value());

    // Tilted down by 10 degrees the horizon rises by f tan(10 degrees)
    auto config = tilted(10.0);
    config.sky = 0.5;
    const PinholeCamera camera(config);
    const real_t horizon = 59.5 - camera.focal_length() * std::tan(config.tilt);
    EXPECT_NEAR(camera.horizon_row(), horizon, 1.0e-9);

    const auto floor = patterned_floor();
    const cv::Mat image = camera.view(floor, 0.0, 0.0, 0.0);
    const int last_sky_row = static_cast<int>(std::floor(horizon));
    for (int r = 0; r <= last_sky_row; ++r)
    {
        EXPECT_EQ(cv::countNonZero(image.row(r) != 128), 0) << "row " << r;
    }
    // Below, the floor's pattern shows
    EXPECT_GT(cv::countNonZero(image.row(110) != 128), 0);
}

TEST(TestPinholeCamera, FindsALineAhead)
{
    // A dark line 4 cm wide along x through y = 0.05, seen from a camera tilted by 35 degrees
    const auto floor =
        FloorImage::draw(6.0, 4.0, 0.005, [](real_t, real_t y) { return std::abs(y - 0.05) < 0.02; });
    const PinholeCamera camera(tilted(35.0));
    const cv::Mat image = camera.view(floor, 0.0, 0.0, 0.0);
    const auto points = camera.line_points(image);
    ASSERT_GE(points.size(), 3u);
    for (const auto &p : points)
    {
        EXPECT_GT(p[0], 0.1);
        EXPECT_NEAR(p[1], 0.05, 0.01);
    }
}

TEST(TestPinholeCamera, IsReadAsASensor)
{
    PinholeCamera camera(tilted(45.0), "Front");
    camera.init();
    EXPECT_EQ(camera.sensor_type(), PinholeCamera::SENSOR_TYPE);
    EXPECT_EQ(camera.last_read_values().size(), 160u * 120u);
    EXPECT_THROW(camera.read_values(), std::logic_error);

    camera.set_floor(std::make_shared<FloorImage>(patterned_floor()));
    EXPECT_THROW(camera.read_values(), std::logic_error);
    camera.set_pose([]() { return std::array<real_t, 3>{0.5, 0.2, 1.0}; });
    const auto &values = camera.read_values();
    ASSERT_EQ(values.size(), 160u * 120u);
    for (const real_t v : values)
    {
        ASSERT_GE(v, 0.0);
        ASSERT_LE(v, 1.0);
    }
    EXPECT_EQ(camera.last_image().rows, 120);
}

TEST(TestPinholeCamera, ReadsItsConfigInDegreesAndChecksIt)
{
    PinholeCamera::Config config;
    config.read(nlohmann::json{{"field_of_view", 90.0}, {"tilt", 30.0}, {"yaw", -15.0},
                               {"height", 0.25}, {"image_width", 320}});
    EXPECT_NEAR(config.field_of_view, 0.5 * PI, 1.0e-12);
    EXPECT_NEAR(config.tilt, PI / 6.0, 1.0e-12);
    EXPECT_NEAR(config.yaw, -PI / 12.0, 1.0e-12);
    EXPECT_DOUBLE_EQ(config.height, 0.25);
    EXPECT_EQ(config.image_width, 320u);
    EXPECT_NEAR(PinholeCamera(config).focal_length(), 160.0, 1.0e-9);

    const auto bad = [](auto change)
    {
        auto c = tilted(30.0);
        change(c);
        return c;
    };
    EXPECT_THROW(PinholeCamera(bad([](auto &c) { c.height = 0.0; })), std::logic_error);
    EXPECT_THROW(PinholeCamera(bad([](auto &c) { c.tilt = -0.1; })), std::logic_error);
    EXPECT_THROW(PinholeCamera(bad([](auto &c) { c.tilt = 2.0; })), std::logic_error);
    EXPECT_THROW(PinholeCamera(bad([](auto &c) { c.field_of_view = PI; })), std::logic_error);
    EXPECT_THROW(PinholeCamera(bad([](auto &c) { c.image_width = 0; })), std::logic_error);
    EXPECT_THROW(PinholeCamera(bad([](auto &c) { c.sky = 1.5; })), std::logic_error);
}
