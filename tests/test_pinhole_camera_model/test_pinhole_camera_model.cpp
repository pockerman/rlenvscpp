#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/geometry/pose3d.h"
#include "bitsim/sensors/pinhole_camera_model.h"

#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

namespace
{

using bitsim::real_t;
using bitsim::RealColVec3d;
using bitsim::geometry::Pose3D;
using bitsim::sensors::PinholeCameraModel;

const real_t PI = bitsim::consts::maths::PI;
const real_t DEG = PI / 180.0;

// 160 x 120 pixels, 60 degrees across, 0.1 m ahead of the body and 0.2 m up, tilted as asked
PinholeCameraModel tilted(real_t tilt_degrees, real_t yaw = 0.0, real_t left = 0.0)
{
    return PinholeCameraModel(160, 120, 60.0 * DEG,
                              PinholeCameraModel::mount_from(0.1, left, 0.2, yaw,
                                                             tilt_degrees * DEG));
}

// A drone 3 m up, heading 30 degrees, pitched 10 degrees nose down and rolled 15 to the right
Pose3D drone() { return Pose3D::from_yaw_pitch_roll(RealColVec3d(1.0, -2.0, 3.0), 30.0 * DEG, 10.0 * DEG, 15.0 * DEG); }

} // namespace

TEST(TestPinholeCameraModel, PixelsAndFloorPointsGoBothWays)
{
    for (const auto &body : {Pose3D(), Pose3D::planar(0.5, 0.2, 1.0), drone()})
    {
        for (const real_t tilt : {15.0, 40.0, 90.0})
        {
            const auto model = tilted(tilt, 0.3, -0.05);
            for (const real_t column : {0.0, 80.0, 159.0})
            {
                for (const real_t row : {80.0, 100.0, 119.0})
                {
                    const auto p = model.floor_point(column, row, body);
                    ASSERT_TRUE(p.has_value()) << "tilt " << tilt << ", row " << row;
                    EXPECT_NEAR(p->z(), 0.0, 1.0e-12);
                    const auto pixel = model.to_pixel(*p, body);
                    ASSERT_TRUE(pixel.has_value());
                    EXPECT_NEAR(pixel->x(), column, 1.0e-8);
                    EXPECT_NEAR(pixel->y(), row, 1.0e-8);

                    // The homography takes the floor point to the same pixel
                    const RealColVec3d h = model.floor_to_image(body) * RealColVec3d(p->x(), p->y(), 1.0);
                    EXPECT_NEAR(h.x() / h.z(), column, 1.0e-8);
                    EXPECT_NEAR(h.y() / h.z(), row, 1.0e-8);
                }
            }
        }
    }
}

TEST(TestPinholeCameraModel, TheMiddleOfTheImageLooksWhereTheTiltPoints)
{
    // At height h tilted t below the horizontal, the optical axis meets the floor h / tan(t)
    // ahead of the camera
    const real_t t = 30.0 * DEG;
    const auto p = tilted(30.0).floor_point(79.5, 59.5, Pose3D());
    ASSERT_TRUE(p.has_value());
    EXPECT_NEAR(p->x(), 0.1 + 0.2 / std::tan(t), 1.0e-12);
    EXPECT_NEAR(p->y(), 0.0, 1.0e-12);

    // Turned to the left, it looks to the left
    const auto q = tilted(30.0, 0.5 * PI).floor_point(79.5, 59.5, Pose3D());
    ASSERT_TRUE(q.has_value());
    EXPECT_NEAR(q->x(), 0.1, 1.0e-12);
    EXPECT_NEAR(q->y(), 0.2 / std::tan(t), 1.0e-12);

    // Further up the image is further away; the left of the image is the body's left
    const auto model = tilted(30.0);
    const auto far = model.floor_point(79.5, 40.0, Pose3D());
    const auto left = model.floor_point(10.0, 59.5, Pose3D());
    ASSERT_TRUE(far && left);
    EXPECT_GT(far->x(), p->x());
    EXPECT_GT(left->y(), 0.0);
}

TEST(TestPinholeCameraModel, OnADroneTheBodysPoseCounts)
{
    // A camera straight down under a drone 3 m up, level: the middle of the image is under it,
    // and the image is as wide on the floor as the field of view says
    const PinholeCameraModel model(160, 120, 60.0 * DEG,
                                   PinholeCameraModel::mount_from(0.0, 0.0, -0.05, 0.0, 0.5 * PI));
    const Pose3D level = Pose3D::from_yaw_pitch_roll(RealColVec3d(2.0, 1.0, 3.0), 0.0, 0.0, 0.0);
    const auto middle = model.floor_point(79.5, 59.5, level);
    ASSERT_TRUE(middle.has_value());
    EXPECT_NEAR(middle->x(), 2.0, 1.0e-12);
    EXPECT_NEAR(middle->y(), 1.0, 1.0e-12);
    const auto left = model.floor_point(-0.5, 59.5, level);
    const auto right = model.floor_point(159.5, 59.5, level);
    ASSERT_TRUE(left && right);
    EXPECT_NEAR(left->y() - right->y(), 2.0 * 2.95 * std::tan(30.0 * DEG), 1.0e-9);

    // Pitched 10 degrees nose down, the middle of the image looks 10 degrees behind the drone:
    // the camera looks down the body's -z, which tilts back
    const Pose3D pitched =
        Pose3D::from_yaw_pitch_roll(RealColVec3d(2.0, 1.0, 3.0), 0.0, 10.0 * DEG, 0.0);
    const auto behind = model.floor_point(79.5, 59.5, pitched);
    ASSERT_TRUE(behind.has_value());
    const RealColVec3d camera = model.camera_pose(pitched).position;
    EXPECT_NEAR(behind->x(), camera.x() - camera.z() * std::tan(10.0 * DEG), 1.0e-9);
}

TEST(TestPinholeCameraModel, TheHorizonIsARowUnlessTheCameraRolls)
{
    // Looking straight ahead the horizon is the middle row
    const auto level = tilted(0.0);
    auto h = level.horizon(Pose3D());
    EXPECT_NEAR(h.a, 0.0, 1.0e-12);
    EXPECT_NEAR(-h.c / h.b, 59.5, 1.0e-9);
    EXPECT_FALSE(level.floor_point(80.0, 50.0, Pose3D()).has_value());
    EXPECT_TRUE(level.floor_point(80.0, 70.0, Pose3D()).has_value());
    // A point behind the camera is in no pixel
    EXPECT_FALSE(level.to_pixel(RealColVec3d(-1.0, 0.0, 0.0), Pose3D()).has_value());

    // Tilted down by 10 degrees the horizon rises by f tan(10 degrees)
    const auto down = tilted(10.0);
    h = down.horizon(Pose3D());
    EXPECT_NEAR(-h.c / h.b, 59.5 - down.focal_length() * std::tan(10.0 * DEG), 1.0e-9);

    // Rolled 15 degrees, right side down, the horizon slants by 15 degrees, rising to the right of
    // the image, and still splits the pixels that see the floor from those that do not
    const Pose3D rolled = Pose3D::from_yaw_pitch_roll(RealColVec3d(0.0, 0.0, 3.0), 0.0, 0.0, 15.0 * DEG);
    h = level.horizon(rolled);
    EXPECT_NEAR(std::atan2(-h.a, h.b), -15.0 * DEG, 1.0e-9);
    for (const real_t column : {0.0, 40.0, 120.0, 159.0})
    {
        for (const real_t row : {0.0, 30.0, 59.0, 61.0, 90.0, 119.0})
        {
            EXPECT_EQ(h.sees_floor(column, row), level.floor_point(column, row, rolled).has_value())
                << column << ", " << row;
        }
    }

    // Straight down, every pixel sees the floor; below the floor, none does
    const auto straight_down = tilted(90.0);
    h = straight_down.horizon(Pose3D());
    EXPECT_EQ(h.a, 0.0);
    EXPECT_EQ(h.b, 0.0);
    EXPECT_GT(h.c, 0.0);
    const Pose3D underground{RealColVec3d(0.0, 0.0, -1.0), bitsim::RealMat3d::Identity()};
    EXPECT_FALSE(straight_down.horizon(underground).sees_floor(80.0, 60.0));
    EXPECT_FALSE(straight_down.floor_point(80.0, 60.0, underground).has_value());
}

TEST(TestPinholeCameraModel, ChecksItsLensAndMount)
{
    const auto mount = PinholeCameraModel::mount_from(0.0, 0.0, 0.2, 0.0, 0.5);
    EXPECT_NEAR(PinholeCameraModel(320, 240, 0.5 * PI, mount).focal_length(), 160.0, 1.0e-9);
    EXPECT_THROW(PinholeCameraModel(0, 120, 1.0, mount), std::logic_error);
    EXPECT_THROW(PinholeCameraModel(160, 120, PI, mount), std::logic_error);
    EXPECT_THROW(PinholeCameraModel(160, 120, 0.0, mount), std::logic_error);
    auto bad = mount;
    bad.rotation *= 2.0;
    EXPECT_THROW(PinholeCameraModel(160, 120, 1.0, bad), std::logic_error);
}
