#ifndef BITSIM_SENSORS_PINHOLE_CAMERA_MODEL_H
#define BITSIM_SENSORS_PINHOLE_CAMERA_MODEL_H

#include "bitsim/bitsim_types.h"
#include "bitsim/geometry/pose3d.h"

#include <optional>

namespace bitsim
{
namespace sensors
{

/**
 * @class PinholeCameraModel
 * @brief The geometry of a pinhole camera mounted on a body, a ground robot or a drone, and where
 * its pixels meet a flat floor. It draws nothing, and needs no image library.
 *
 * The camera has square pixels and a horizontal field of view; its focal length in pixels is
 * \f$f = (W / 2) / \tan(\mathrm{fov} / 2)\f$ for an image W pixels wide, and the optical axis goes
 * through the middle of the image, \f$(c_x, c_y) = ((W - 1) / 2, (H - 1) / 2)\f$: pixel centres
 * are at whole numbers. The camera's own frame has x to the right of the image, y down it and z
 * along the optical axis.
 *
 * The camera is fixed to a body, and its mount is its pose in the body's frame. Given the body's
 * pose in the world, the camera's is `body * mount`. mount_from() builds a mount from where the
 * camera is on the body and how it is turned, for a body with x forward, y to its left and z up.
 *
 * The floor is the plane z = 0 of the world. The ray of each pixel meets it at one point, if it
 * points down and the camera is above the floor, and the map from the floor to the image is a
 * homography, floor_to_image(). The pixels that see the floor are on one side of a straight line,
 * the horizon(): a row of the image when the camera does not roll, a slanted line when it does.
 */
class PinholeCameraModel
{
  public:
    ///
    /// @brief The horizon in the image: the pixel (column, row) sees the floor where
    /// a column + b row + c > 0. With a = b = 0, every pixel sees the floor if c > 0 and none does
    /// otherwise, as for a camera that looks straight down or one below the floor
    ///
    struct Horizon
    {
        real_t a{0.0};
        real_t b{0.0};
        real_t c{0.0};

        bool sees_floor(real_t column, real_t row) const noexcept
        {
            return a * column + b * row + c > 0.0;
        }
    };

    ///
    /// @brief The mount of a camera forward, left and up of the body's origin [m], with its
    /// optical axis turned yaw to the left of the body's x axis, tilted tilt below the body's
    /// x-y plane, and rolled roll about the optical axis: a positive roll lowers the right of the
    /// camera, as a body rolling to its right does [rad].
    /// The camera's rotation in the body is \f$R_z(\mathrm{yaw})\, R_y(\mathrm{tilt})\,
    /// R_x(\mathrm{roll})\, R_0\f$, where \f$R_0\f$ points the optical axis along the body's x and
    /// the image's x to the body's right
    ///
    static geometry::Pose3D mount_from(real_t forward, real_t left, real_t up, real_t yaw,
                                       real_t tilt, real_t roll = 0.0);

    ///
    /// @brief A camera of image_width x image_height pixels, field_of_view across [rad], fixed to
    /// a body at mount
    /// @throws std::logic_error for an empty image, a field of view outside (0, pi), or a mount
    /// whose rotation is not a rotation
    ///
    PinholeCameraModel(uint_t image_width, uint_t image_height, real_t field_of_view,
                       const geometry::Pose3D &mount);

    uint_t image_width() const noexcept { return image_width_; }
    uint_t image_height() const noexcept { return image_height_; }
    real_t field_of_view() const noexcept { return field_of_view_; }
    const geometry::Pose3D &mount() const noexcept { return mount_; }

    ///
    /// @brief The focal length [pixels]
    ///
    real_t focal_length() const noexcept { return focal_; }

    ///
    /// @brief The camera matrix K: the focal length and the middle of the image
    ///
    RealMat3d intrinsic_matrix() const;

    ///
    /// @brief The camera's pose in the world for the body's
    ///
    geometry::Pose3D camera_pose(const geometry::Pose3D &body) const { return body * mount_; }

    ///
    /// @brief The direction of the ray of a pixel in the world, not of unit length
    ///
    RealColVec3d ray(real_t column, real_t row, const geometry::Pose3D &body) const;

    ///
    /// @brief Where the ray of a pixel meets the floor, in the world, z = 0; nothing if the pixel
    /// does not see the floor
    ///
    std::optional<RealColVec3d> floor_point(real_t column, real_t row,
                                            const geometry::Pose3D &body) const;

    ///
    /// @brief The pixel {column, row}, with fractions, a point of the world is in; nothing if it is
    /// behind the camera. The pixel may be outside the image
    ///
    std::optional<RealColVec2d> to_pixel(const RealColVec3d &point,
                                         const geometry::Pose3D &body) const;

    ///
    /// @brief The homography from the floor, (x, y, 1) in the world, to the image,
    /// \f$K (r_1\ r_2\ t)\f$ with \f$r_1, r_2\f$ the first two columns of the world's rotation in
    /// the camera's frame and t where the world's origin is in it. It holds for the pixels that
    /// see the floor
    ///
    RealMat3d floor_to_image(const geometry::Pose3D &body) const;

    ///
    /// @brief Which pixels see the floor
    ///
    Horizon horizon(const geometry::Pose3D &body) const;

  private:
    uint_t image_width_;
    uint_t image_height_;
    real_t field_of_view_;
    geometry::Pose3D mount_;
    real_t focal_{0.0};
};

} // namespace sensors
} // namespace bitsim

#endif // BITSIM_SENSORS_PINHOLE_CAMERA_MODEL_H
