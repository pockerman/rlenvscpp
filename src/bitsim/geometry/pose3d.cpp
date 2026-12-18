#include "bitsim/geometry/pose3d.h"

#include "bitsim/geometry/rotations.h"

namespace bitsim
{
namespace geometry
{

Pose3D Pose3D::planar(real_t x, real_t y, real_t yaw)
{
    return Pose3D{RealColVec3d(x, y, 0.0), rot_z(yaw)};
}

Pose3D Pose3D::from_yaw_pitch_roll(const RealColVec3d &position, real_t yaw, real_t pitch,
                                   real_t roll)
{
    return Pose3D{position, geometry::from_yaw_pitch_roll({yaw, pitch, roll})};
}

Pose3D Pose3D::inverse() const
{
    const RealMat3d rt = rotation.transpose();
    return Pose3D{-(rt * position), rt};
}

Pose3D operator*(const Pose3D &a_b, const Pose3D &b_c)
{
    return Pose3D{a_b.to_parent(b_c.position), a_b.rotation * b_c.rotation};
}

} // namespace geometry
} // namespace bitsim
