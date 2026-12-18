#ifndef BITSIM_SENSORS_PINHOLE_CAMERA_H
#define BITSIM_SENSORS_PINHOLE_CAMERA_H

#include "bitsim/bitsim_config.h"

#ifdef BITSIM_OPENCV

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/sensors/downward_camera.h"
#include "bitsim/sensors/sensor_base.h"

#include <opencv2/core.hpp>

#include <array>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace bitsim
{
namespace sensors
{

/**
 * @class PinholeCamera
 * @brief A pinhole camera on a robot, mounted at any height and tilt, that looks at a flat floor.
 *
 * The camera has square pixels and a horizontal field of view; its focal length in pixels is
 * \f$f = (W / 2) / \tan(\mathrm{fov} / 2)\f$ for an image W pixels wide, and the optical axis goes
 * through the middle of the image. It is mounted `forward` metres ahead of the robot's reference
 * point, usually the centre of its axle, `left` metres to its left and `height` metres above the
 * floor, turned `yaw` to the left of the robot's heading and tilted `tilt` below the horizontal:
 * 0 looks straight ahead, \f$\pi/2\f$ straight down.
 *
 * The ray of each pixel meets the floor at one point, if it points below the horizon, and the map
 * from the floor to the image is a homography: view() samples a FloorImage with it, so it costs
 * the same whatever the pose. Rows on or above the horizon show the sky, `sky` in brightness.
 * The camera sees only the floor: bodies in a Chrono world do not show in it.
 *
 * Looking straight down at the floor, the homography is a scale and a rotation, and the camera
 * sees what a DownwardCamera with the same footprint sees: a DownwardCamera is this camera with
 * tilt \f$\pi/2\f$. Tilted forward, it sees in perspective, as a real camera on a line follower
 * does: further and with less detail towards the top of the image.
 *
 * Like DownwardCamera it is a SensorBase that a SensorManager reads at its update rate; to be read
 * it needs a floor, set_floor(), and where the robot is, set_pose(). A CHRONO_DiffDriveRobot sets
 * the pose of its cameras itself.
 */
class PinholeCamera : public SensorBase
{
  public:
    ///
    /// @brief The type of the sensor, SensorBase::sensor_type
    ///
    static const std::string SENSOR_TYPE;

    ///
    /// @brief Where the robot is: {x, y, yaw} of its reference point [m, m, rad]
    ///
    using PoseSource = std::function<std::array<real_t, 3>()>;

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

        real_t forward{0.1}; ///< how far ahead of the reference point the camera is [m]
        real_t left{0.0};    ///< how far to the left of it [m]
        real_t height{0.2};  ///< how high above the floor [m]

        ///
        /// @brief How far the camera is tilted below the horizontal, in [0, pi/2]: 0 looks ahead,
        /// pi/2 straight down [rad]
        ///
        real_t tilt{0.7};

        ///
        /// @brief How far the camera is turned to the left of the robot's heading [rad]
        ///
        real_t yaw{0.0};

        ///
        /// @brief The brightness of the sky, and of the floor outside the FloorImage, 0 to 1
        ///
        real_t sky{1.0};

        ///
        /// @brief How many images the camera takes per second [1/s]
        ///
        real_t update_rate{20.0};

        ///
        /// @brief Read the values that the json gives. The angles field_of_view, tilt and yaw are
        /// in degrees there
        ///
        void read(const nlohmann::json &j);
    };

    ///
    /// @brief A camera with the default Config
    ///
    PinholeCamera();

    ///
    /// @brief A camera named name, read config.update_rate times a second
    /// @throws std::logic_error for an image, field of view, height, tilt or rate out of range
    ///
    explicit PinholeCamera(const Config &config,
                           const std::string &name = bitsim::consts::INVALID_STR);

    const Config &config() const noexcept { return config_; }

    ///
    /// @brief The focal length [pixels]
    ///
    real_t focal_length() const noexcept { return focal_; }

    ///
    /// @brief Enable the camera; its values are the sky until the first read
    ///
    void init() override;

    ///
    /// @brief Take an image of the floor from where the pose source says the robot is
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
    /// @brief What the camera sees with the robot at (x, y) heading yaw. Rows on or above the
    /// horizon, and floor outside the image, show the sky
    ///
    cv::Mat view(const FloorImage &floor, real_t x, real_t y, real_t yaw) const;

    ///
    /// @brief Where the ray of a pixel meets the floor, relative to the robot
    /// @return {forward, left} [m], or nothing if the pixel is on or above the horizon
    ///
    std::optional<std::array<real_t, 2>> to_robot(real_t column, real_t row) const;

    ///
    /// @brief The pixel, with fractions, that sees the point of the floor forward metres ahead of
    /// the robot and left metres to its left; nothing if the point is behind the camera
    ///
    std::optional<std::array<real_t, 2>> to_pixel(real_t forward, real_t left) const;

    ///
    /// @brief The row of the horizon, with fractions: rows below it, larger, see the floor.
    /// Negative if the whole image sees the floor
    ///
    real_t horizon_row() const noexcept;

    ///
    /// @brief Where a dark line crosses the camera's image, as DownwardCamera::line_points finds
    /// it: the image below the horizon is cut into n_bands bands, and for each band with enough
    /// dark pixels, the middle of them, relative to the robot [m], forward and to its left
    ///
    std::vector<std::array<real_t, 2>> line_points(const cv::Mat &view, uint_t n_bands = 4,
                                                   real_t dark_ratio = 0.6,
                                                   real_t min_share = 0.02) const;

  private:
    Config config_;
    real_t focal_{0.0};
    // the rotation from the camera's frame (x right, y down, z along the optical axis) to the
    // robot's (x forward, y left, z up), and where the camera is in the robot's frame
    cv::Matx33d rotation_;
    cv::Vec3d position_;
    std::shared_ptr<const FloorImage> floor_;
    PoseSource pose_;
    cv::Mat image_;

    // the ray of a pixel in the robot's frame
    cv::Vec3d ray_(real_t column, real_t row) const;
    // the homography from the floor, in the robot's frame (forward, left, 1), to the image
    cv::Matx33d robot_to_image_() const;
};

} // namespace sensors
} // namespace bitsim

#endif
#endif // BITSIM_SENSORS_PINHOLE_CAMERA_H
