#ifndef BITSIM_SENSORS_PINHOLE_CAMERA_H
#define BITSIM_SENSORS_PINHOLE_CAMERA_H

#include "bitsim/bitsim_config.h"

#ifdef BITSIM_OPENCV

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/geometry/pose3d.h"
#include "bitsim/sensors/downward_camera.h"
#include "bitsim/sensors/pinhole_camera_model.h"
#include "bitsim/sensors/sensor_base.h"

#include <opencv2/core.hpp>

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace bitsim
{
namespace sensors
{

/**
 * @class PinholeCamera
 * @brief A pinhole camera on a ground robot or a drone that takes pictures of a flat floor, with
 * OpenCV.
 *
 * Its geometry is a PinholeCameraModel, model(), which needs no image library: where its pixels
 * look, and the homography from the floor to the image. The camera is mounted `forward`, `left`
 * and `up` of the body's origin, turned `yaw` to the left, tilted `tilt` down and rolled `roll`, as
 * PinholeCameraModel::mount_from says.
 *
 * view() warps a FloorImage with the homography, so a picture costs the same whatever the pose,
 * and no 3D renderer is needed. Pixels that do not see the floor, above the horizon or with the
 * camera below the floor, show the sky, `sky` in brightness. The camera sees only the floor:
 * bodies in a Chrono world do not show in it.
 *
 * On a ground robot the body's pose is geometry::Pose3D::planar, on the floor, and `up` is the
 * camera's height above it; looking straight down the camera then sees what a DownwardCamera with
 * the same footprint sees. On a drone the pose has a height, roll and pitch, and the horizon
 * slants when the drone rolls.
 *
 * Like DownwardCamera it is a SensorBase that a SensorManager reads at its update rate; to be read
 * it needs a floor, set_floor(), and the body's pose, set_pose(). A CHRONO_DiffDriveRobot sets the
 * pose of its cameras itself. dark_line_points(), in camera_line_detection.h, finds a line in
 * its images.
 */
class PinholeCamera : public SensorBase
{
  public:
    ///
    /// @brief The type of the sensor, SensorBase::sensor_type
    ///
    static const std::string SENSOR_TYPE;

    ///
    /// @brief The pose of the body the camera is on, in the world
    ///
    using PoseSource = std::function<geometry::Pose3D()>;

    ///
    /// @brief The camera's lens, image and mounting
    ///
    struct Config
    {
        uint_t image_width{160};  ///< [pixels]
        uint_t image_height{120}; ///< [pixels]

        ///
        /// @brief The horizontal field of view, in (0, pi) [rad]
        ///
        real_t field_of_view{1.2};

        real_t forward{0.1}; ///< how far ahead of the body's origin the camera is [m]
        real_t left{0.0};    ///< how far to its left [m]
        real_t up{0.2};      ///< how far above it; on a ground robot, above the floor [m]

        ///
        /// @brief How far the camera is turned to the left of the body's x axis [rad]
        ///
        real_t yaw{0.0};

        ///
        /// @brief How far the camera is tilted below the body's x-y plane, in [-pi/2, pi/2]: 0
        /// looks ahead, pi/2 straight down [rad]
        ///
        real_t tilt{0.7};

        ///
        /// @brief How far the camera is rolled about its optical axis: positive lowers its right
        /// [rad]
        ///
        real_t roll{0.0};

        ///
        /// @brief The brightness of the sky, and of the floor outside the FloorImage, 0 to 1
        ///
        real_t sky{1.0};

        ///
        /// @brief How many images the camera takes per second [1/s]
        ///
        real_t update_rate{20.0};

        ///
        /// @brief Read the values that the json gives. The angles field_of_view, yaw, tilt and
        /// roll are in degrees there
        ///
        void read(const nlohmann::json &j);
    };

    ///
    /// @brief Check a Config
    /// @throws std::logic_error for an image, field of view, tilt, sky or rate out of range
    ///
    static void validate_config(const Config &config);

    ///
    /// @brief A camera with the default Config
    ///
    PinholeCamera();

    ///
    /// @brief A camera named name, read config.update_rate times a second
    /// @throws std::logic_error as validate_config
    ///
    explicit PinholeCamera(const Config &config,
                           const std::string &name = bitsim::consts::INVALID_STR);

    const Config &config() const noexcept { return config_; }

    ///
    /// @brief Where the camera's pixels look
    ///
    const PinholeCameraModel &model() const noexcept { return model_; }

    ///
    /// @brief Enable the camera; its values are the sky until the first read
    ///
    void init() override;

    ///
    /// @brief Take an image of the floor from where the pose source says the body is
    /// @return The brightness of each pixel, 0 to 1, row by row
    /// @throws std::logic_error if the camera has no floor or no pose source
    ///
    const std::vector<real_t> &read_values() override;

    std::string backend_type_str() const override { return "SIMULATION"; }
    std::string sensor_units() const override { return "brightness"; }

    void set_floor(std::shared_ptr<const FloorImage> floor) { floor_ = std::move(floor); }
    std::shared_ptr<const FloorImage> floor() const noexcept { return floor_; }
    void set_pose(PoseSource pose) { pose_ = std::move(pose); }

    ///
    /// @return The image of the last read, 8 bit grey or BGR as the floor is; empty before the
    /// first read
    ///
    const cv::Mat &last_image() const noexcept { return image_; }

    ///
    /// @brief What the camera sees with the body at pose. Pixels that do not see the floor, and
    /// floor outside the image, show the sky
    ///
    cv::Mat view(const FloorImage &floor, const geometry::Pose3D &body) const;

  private:
    Config config_;
    PinholeCameraModel model_;
    std::shared_ptr<const FloorImage> floor_;
    PoseSource pose_;
    cv::Mat image_;

    // the model the config asks for, once validate_config has checked it
    static PinholeCameraModel make_model_(const Config &config);
    // throws if the camera cannot be read
    void check_can_read_() const;
};

///
/// @brief Which pixels of a camera's image see the floor, with the body at pose: 255 where they do,
/// 0 elsewhere, 8 bit
///
cv::Mat floor_mask(const PinholeCameraModel &model, const geometry::Pose3D &body);

} // namespace sensors
} // namespace bitsim

#endif
#endif // BITSIM_SENSORS_PINHOLE_CAMERA_H
