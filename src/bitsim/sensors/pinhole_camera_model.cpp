#include "bitsim/sensors/pinhole_camera_model.h"

#include "bitsim/bitsim_consts.h"
#include "bitsim/geometry/rotations.h"

#include <cmath>
#include <stdexcept>

namespace bitsim
{
namespace sensors
{

namespace
{
// A ray this close to horizontal never meets the floor, and a camera this close to the floor sees
// none of it
const real_t TINY = 1.0e-12;
} // namespace

geometry::Pose3D PinholeCameraModel::mount_from(real_t forward, real_t left, real_t up, real_t yaw,
                                                real_t tilt, real_t roll)
{
    // Looking ahead, the camera's x (right), y (down) and z (the optical axis) are the body's -y,
    // -z and x
    RealMat3d ahead;
    ahead << 0.0, 0.0, 1.0, //
        -1.0, 0.0, 0.0,     //
        0.0, -1.0, 0.0;
    return geometry::Pose3D{RealColVec3d(forward, left, up), geometry::rot_z(yaw) *
                                                                 geometry::rot_y(tilt) *
                                                                 geometry::rot_x(roll) * ahead};
}

PinholeCameraModel::PinholeCameraModel(uint_t image_width, uint_t image_height,
                                       real_t field_of_view, const geometry::Pose3D &mount)
    : image_width_(image_width), image_height_(image_height), field_of_view_(field_of_view),
      mount_(mount)
{
    if (image_width == 0 || image_height == 0)
    {
        throw std::logic_error("A pinhole camera needs an image of positive size");
    }
    if (field_of_view <= 0.0 || field_of_view >= consts::maths::PI)
    {
        throw std::logic_error("A pinhole camera needs a field of view in (0, pi)");
    }
    if (!geometry::is_rotation(mount.rotation))
    {
        throw std::logic_error("The mount of a pinhole camera needs a rotation");
    }
    focal_ = 0.5 * image_width / std::tan(0.5 * field_of_view);
}

RealMat3d PinholeCameraModel::intrinsic_matrix() const
{
    RealMat3d K;
    K << focal_, 0.0, 0.5 * (image_width_ - 1.0), //
        0.0, focal_, 0.5 * (image_height_ - 1.0), //
        0.0, 0.0, 1.0;
    return K;
}

RealColVec3d PinholeCameraModel::ray(real_t column, real_t row, const geometry::Pose3D &body) const
{
    const real_t cx = 0.5 * (image_width_ - 1.0);
    const real_t cy = 0.5 * (image_height_ - 1.0);
    return camera_pose(body).rotation *
           RealColVec3d((column - cx) / focal_, (row - cy) / focal_, 1.0);
}

std::optional<RealColVec3d> PinholeCameraModel::floor_point(real_t column, real_t row,
                                                            const geometry::Pose3D &body) const
{
    const geometry::Pose3D camera = camera_pose(body);
    const RealColVec3d d = ray(column, row, body);
    if (camera.position.z() < TINY || d.z() > -TINY)
    {
        return std::nullopt;
    }
    const real_t s = -camera.position.z() / d.z();
    return RealColVec3d(camera.position.x() + s * d.x(), camera.position.y() + s * d.y(), 0.0);
}

std::optional<RealColVec2d> PinholeCameraModel::to_pixel(const RealColVec3d &point,
                                                         const geometry::Pose3D &body) const
{
    const RealColVec3d q = camera_pose(body).to_local(point);
    if (q.z() <= TINY)
    {
        return std::nullopt;
    }
    const real_t cx = 0.5 * (image_width_ - 1.0);
    const real_t cy = 0.5 * (image_height_ - 1.0);
    return RealColVec2d(focal_ * q.x() / q.z() + cx, focal_ * q.y() / q.z() + cy);
}

RealMat3d PinholeCameraModel::floor_to_image(const geometry::Pose3D &body) const
{
    // A point (x, y, 0) of the world is at R^T x e1 + R^T y e2 + t in the camera's frame
    const geometry::Pose3D world_in_camera = camera_pose(body).inverse();
    RealMat3d extrinsic;
    extrinsic.col(0) = world_in_camera.rotation.col(0);
    extrinsic.col(1) = world_in_camera.rotation.col(1);
    extrinsic.col(2) = world_in_camera.position;
    return intrinsic_matrix() * extrinsic;
}

PinholeCameraModel::Horizon PinholeCameraModel::horizon(const geometry::Pose3D &body) const
{
    const geometry::Pose3D camera = camera_pose(body);
    if (camera.position.z() < TINY)
    {
        return Horizon{0.0, 0.0, -1.0};
    }
    // A ray R ((u - cx) / f, (v - cy) / f, 1) points down where -(its z) > 0; g is minus the last
    // row of R
    const RealColVec3d g = -camera.rotation.row(2).transpose();
    const real_t cx = 0.5 * (image_width_ - 1.0);
    const real_t cy = 0.5 * (image_height_ - 1.0);
    Horizon h{g.x() / focal_, g.y() / focal_, g.z() - (g.x() * cx + g.y() * cy) / focal_};
    // Rays this close to horizontal do not meet the floor
    if (std::abs(h.a) < TINY && std::abs(h.b) < TINY)
    {
        h.a = 0.0;
        h.b = 0.0;
    }
    h.c -= TINY;
    return h;
}

} // namespace sensors
} // namespace bitsim
