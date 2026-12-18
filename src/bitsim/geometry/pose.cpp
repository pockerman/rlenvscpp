#include "bitsim/geometry/pose.h"

#include "bitsim/geometry/rotations.h"

namespace bitsim
{
namespace geometry
{

Pose Pose::planar(real_t x, real_t y, real_t yaw)
{
    return Pose{RealColVec3d(x, y, 0.0), rot_z(yaw)};
}

Pose Pose::from_yaw_pitch_roll(const RealColVec3d &position, real_t yaw, real_t pitch, real_t roll)
{
    return Pose{position, geometry::from_yaw_pitch_roll({yaw, pitch, roll})};
}

Pose Pose::inverse() const
{
    const auto rt = RealMat3d(rotation.transpose());
    return Pose{-(rt * position), rt};
}

Pose operator*(const Pose &a_b, const Pose &b_c)
{
    return Pose{a_b.to_parent(b_c.position), a_b.rotation * b_c.rotation};
}

} // namespace geometry
} // namespace bitsim
