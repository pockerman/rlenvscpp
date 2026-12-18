#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/geometry/pose.h"
#include "bitsim/geometry/rotations.h"

#include <gtest/gtest.h>

#include <cmath>

namespace
{
using bitsim::real_t;
using bitsim::RealColVec3d;
using bitsim::geometry::Pose;

const auto PI = bitsim::consts::maths::PI;
} // namespace

TEST(TestPose, APlanarPoseIsOnTheFloorAndTurnsAboutZ)
{
    const auto pose = Pose::planar(1.0, 2.0, 0.5 * PI);
    // A point 1 m ahead of the body is 1 m along the world's y
    const auto p = pose.to_parent(RealColVec3d(1.0, 0.0, 0.0));
    EXPECT_NEAR(p.x(), 1.0, 1.0e-12);
    EXPECT_NEAR(p.y(), 3.0, 1.0e-12);
    EXPECT_NEAR(p.z(), 0.0, 1.0e-12);
    EXPECT_TRUE(bitsim::geometry::is_rotation(pose.rotation));
}

TEST(TestPose, ToLocalUndoesToParent)
{
    const auto pose = Pose::from_yaw_pitch_roll(RealColVec3d(0.3, -1.0, 2.0), 0.4, -0.2, 0.7);
    const auto p = RealColVec3d(0.5, 0.25, -1.5);
    EXPECT_TRUE(pose.to_local(pose.to_parent(p)).isApprox(p, 1.0e-12));
    EXPECT_TRUE(pose.inverse().to_parent(p).isApprox(pose.to_local(p), 1.0e-12));
}

TEST(TestPose, PosesCompose)
{
    // A camera 0.1 m ahead of a drone that is 2 m up and turned to the world's y
    const auto drone = Pose::from_yaw_pitch_roll(RealColVec3d(1.0, 1.0, 2.0), 0.5 * PI, 0.0, 0.0);
    const auto mount = Pose{RealColVec3d(0.1, 0.0, 0.0), bitsim::geometry::rot_y(0.3)};
    const auto camera = drone * mount;
    EXPECT_TRUE(camera.position.isApprox(RealColVec3d(1.0, 1.1, 2.0), 1.0e-12));

    const auto p = RealColVec3d(0.2, -0.3, 0.4);
    EXPECT_TRUE(camera.to_parent(p).isApprox(drone.to_parent(mount.to_parent(p)), 1.0e-12));

    const auto identity = camera * camera.inverse();
    EXPECT_LT(identity.position.norm(), 1.0e-12);
    EXPECT_TRUE(identity.rotation.isApprox(bitsim::RealMat3d::Identity(), 1.0e-12));
}
