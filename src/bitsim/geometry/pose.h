#ifndef BITSIM_GEOMETRY_POSE_H
#define BITSIM_GEOMETRY_POSE_H

/**
 * \file
 * \brief Where a body is and which way it faces, in 3D or on the plane: a position and a rotation.
 */

#include "bitsim/bitsim_types.h"

namespace bitsim
{
namespace geometry
{

///
/// @brief The pose of a frame B in a frame A: where B's origin is in A, and the rotation
/// \f$R_{AB}\f$, the orientation of B expressed in A, as in rotations.h. A point p of B is then at
/// \f$R_{AB}\, p + \mathrm{position}\f$ in A.
///
/// A pose in the plane, {x, y, yaw}, is a planar() Pose: z = 0, no roll and no pitch, as for a
/// robot on the floor. A drone has all six.
///
/// Poses compose: if `drone` is the pose of a drone in the world and `mount` the pose of its
/// camera on the drone, `drone * mount` is the pose of the camera in the world.
///
struct Pose
{
    RealColVec3d position{RealColVec3d::Zero()};
    RealMat3d rotation{RealMat3d::Identity()};

    ///
    /// @brief The pose of a body on the floor at (x, y), heading yaw [m, m, rad]
    ///
    static Pose planar(real_t x, real_t y, real_t yaw);

    ///
    /// @brief The pose at position with rotation \f$R_z(\mathrm{yaw})\, R_y(\mathrm{pitch})\,
    /// R_x(\mathrm{roll})\f$ [m, rad]
    ///
    static Pose from_yaw_pitch_roll(const RealColVec3d &position, real_t yaw, real_t pitch,
                                    real_t roll);

    ///
    /// @brief A point given in this frame, in the frame the pose is given in
    ///
    RealColVec3d to_parent(const RealColVec3d &point) const { return rotation * point + position; }

    ///
    /// @brief A point given in the frame the pose is given in, in this frame
    ///
    RealColVec3d to_local(const RealColVec3d &point) const
    {
        return rotation.transpose() * (point - position);
    }

    ///
    /// @brief The pose of A in B, for this the pose of B in A
    ///
    Pose inverse() const;
};

///
/// @brief The pose of C in A, from the pose of B in A and that of C in B
///
Pose operator*(const Pose &a_b, const Pose &b_c);

} // namespace geometry
} // namespace bitsim

#endif // BITSIM_GEOMETRY_POSE_H
