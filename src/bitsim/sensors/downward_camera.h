#ifndef BITSIM_SENSORS_DOWNWARD_CAMERA_H
#define BITSIM_SENSORS_DOWNWARD_CAMERA_H

#include "bitsim/bitsim_config.h"

#ifdef BITSIM_OPENCV

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/sensors/backends/camera_backend_base.h"
#include "bitsim/sensors/sensor_base.h"

#include <opencv2/core.hpp>

#include <array>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace bitsim
{
namespace sensors
{

///
/// @brief An image of the floor, centred on the world origin
///
/// @details The image covers width() x height() metres of the floor. Its
/// centre is at the origin, its columns grow with x and its rows grow against
/// y, so the top of the image is the side of the floor with the largest y.
///
class FloorImage
{
  public:
    ///
    /// @brief Constructor
    /// @param image The image of the floor
    /// @param width The width of the floor the image covers, along x [m]
    ///
    FloorImage(const cv::Mat &image, real_t width);

    ///
    /// @brief Draw a floor: a grey picture of width x height metres of paper, with ink wherever
    /// is_ink(x, y) is true
    ///
    /// @param width The width of the floor, along x [m]
    /// @param height The height of the floor, along y [m]
    /// @param metres_per_pixel The size of a pixel [m]
    /// @param is_ink Whether the point (x, y) of the floor is inked
    /// @param paper The brightness of the paper, 0 to 255
    /// @param ink The brightness of the ink
    ///
    static FloorImage draw(real_t width, real_t height, real_t metres_per_pixel,
                           const std::function<bool(real_t, real_t)> &is_ink, uchar paper = 235,
                           uchar ink = 25);

    ///
    /// @brief Write the image as a colour PNG, for a texture: Irrlicht reads colour pictures more
    /// reliably than grey ones. Throws if the file cannot be written
    ///
    void write_texture(const std::string &path) const;

    const cv::Mat &image() const noexcept { return image_; }

    ///
    /// @brief The width of the floor, along x [m]
    ///
    real_t width() const noexcept { return width_; }

    ///
    /// @brief The height of the floor, along y [m]
    ///
    real_t height() const noexcept { return metres_per_pixel_ * image_.rows; }

    ///
    /// @brief The size of a pixel [m]
    ///
    real_t metres_per_pixel() const noexcept { return metres_per_pixel_; }

    ///
    /// @brief The pixel, with fractions, at the given point of the floor
    ///
    cv::Point2d to_pixel(real_t x, real_t y) const;

    ///
    /// @brief The point of the floor at the given pixel, with fractions
    ///
    std::array<real_t, 2> to_world(const cv::Point2d &pixel) const;

    ///
    /// @brief How bright the floor is at a point, from 0 for black to 1 for
    /// white: the brightness of the pixel there. Outside the image the floor is
    /// white. A simulated infrared element looking at the floor reads this, see
    /// backends::SIM_InfraredBackend and worlds::WorldBase::floor_reflectance
    ///
    real_t reflectance(real_t x, real_t y) const;

  private:
    cv::Mat image_;
    real_t width_;
    real_t metres_per_pixel_;
};

///
/// @brief A camera on a robot that looks straight down at the floor ahead
///
/// @details The camera sees a rectangle of the floor centred offset metres
/// ahead of the robot's reference point, usually the centre of its axle. The
/// rows of its image run from the far edge of that rectangle, row 0, to the
/// near edge, and the columns from the robot's left, column 0, to its right,
/// as a camera that faces forward and tilts down would show them.
///
/// Why straight down: a line follower needs to see only the floor just ahead, and looking straight
/// down, each pixel is the same size of floor, so finding the line is a threshold and a pixel is a
/// point ahead of the robot by a linear map, to_robot(). Over a flat floor the image is a rotated
/// and scaled window of a FloorImage, so no 3D renderer is needed. It is the special case of a
/// PinholeCamera tilted straight down, which sees what this camera sees; tilted forward, a
/// PinholeCamera sees further, in perspective, as the camera of a real line follower usually does.
///
/// The camera is a SensorBase, so a SensorManager reads it at its update rate. To be read it
/// needs a floor to look at, set_floor(), and where the robot is, set_pose(); a
/// CHRONO_DiffDriveRobot sets the pose of its camera itself. Each read takes a view, last_image(),
/// and its values are the brightness of the pixels, from 0 for black to 1 for white, row by row.
/// view() takes a view of any floor from any pose, without changing what the camera last read.
///
class DownwardCamera : public SensorBase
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
    /// @brief The camera's mounting and image
    ///
    struct Config
    {
        ///
        /// @brief How far ahead of the reference point the centre of the
        /// view is [m]
        ///
        real_t offset{0.35};

        ///
        /// @brief The length of the floor the camera sees along the robot's
        /// heading [m]
        ///
        real_t view_length{0.3};

        ///
        /// @brief The width of the floor the camera sees across the robot [m]
        ///
        real_t view_width{0.4};

        ///
        /// @brief The size of the camera's image [pixels]
        ///
        uint_t image_width{160};
        uint_t image_height{120};

        ///
        /// @brief How many images the camera takes per second [1/s]
        ///
        real_t update_rate{20.0};

        ///
        /// @brief Read the values that the json gives
        ///
        void read(const nlohmann::json &j);
    };

    ///
    /// @brief A camera with the default Config
    ///
    DownwardCamera();

    ///
    /// @brief A camera named name, read config.update_rate times a second
    ///
    explicit DownwardCamera(const Config &config,
                            const std::string &name = bitsim::consts::INVALID_STR);

    const Config &config() const noexcept { return config_; }

    ///
    /// @brief Enable the camera; its values are a white image until the first read
    ///
    void init() override;

    ///
    /// @brief Take an image: with a backend, its latest frame, resized to the camera's image size;
    /// without one, a view of the floor from where the pose source says the robot is
    /// @return The brightness of each pixel, 0 to 1, row by row
    /// @throws std::logic_error without a backend, if the camera has no floor or no pose source
    ///
    const std::vector<real_t> &read_values() override;

    ///
    /// @return The type of the backend; SIMULATION without one
    ///
    std::string backend_type_str() const override;
    std::string sensor_units() const override { return "brightness"; }

    ///
    /// @brief Set the floor the camera looks at
    ///
    void set_floor(std::shared_ptr<const FloorImage> floor) { floor_ = std::move(floor); }

    ///
    /// @return The floor the camera looks at; null if it has none
    ///
    std::shared_ptr<const FloorImage> floor() const noexcept { return floor_; }

    ///
    /// @brief Set where the robot is when the camera is read
    ///
    void set_pose(PoseSource pose) { pose_ = std::move(pose); }

    ///
    /// @brief Take the images from a real camera, mounted so that its picture shows the rectangle
    /// of the floor that the Config describes, instead of from a floor and a pose. Until the
    /// backend has a frame the camera sees a white image
    ///
    void set_backend(std::shared_ptr<backends::CameraBackendBase> backend)
    {
        backend_ = std::move(backend);
    }

    ///
    /// @return The backend the images come from; null for a simulated camera
    ///
    std::shared_ptr<backends::CameraBackendBase> backend() const noexcept { return backend_; }

    ///
    /// @return The backend's index of the frame of the last read; 0 before the first frame and
    /// for a simulated camera
    ///
    uint_t frame_index() const noexcept { return frame_index_; }

    ///
    /// @return The image of the last read, 8 bit grey or BGR as the floor is; empty before the
    /// first read
    ///
    const cv::Mat &last_image() const noexcept { return image_; }

    ///
    /// @brief What the camera sees with the robot at (x, y) heading yaw
    /// @details Floor outside the image is white
    ///
    cv::Mat view(const FloorImage &floor, real_t x, real_t y, real_t yaw) const;

    ///
    /// @brief Where a pixel of the camera's image is relative to the robot
    /// @return {forward, left}: metres ahead of the reference point and metres
    /// to its left
    ///
    std::array<real_t, 2> to_robot(real_t column, real_t row) const;

    ///
    /// @brief Where a dark line crosses the camera's image: the image is cut into n_bands bands
    /// across the robot's heading, and for each band with enough dark pixels in it, the middle of
    /// them, relative to the robot [m], forward and to its left, as to_robot gives them.
    ///
    /// @param view What the camera sees, grey or BGR
    /// @param n_bands How many bands to cut the image into, along the heading
    /// @param dark_ratio A pixel darker than this share of the brightest pixel is line
    /// @param min_share A band needs this share of its pixels dark to count
    ///
    std::vector<std::array<real_t, 2>> line_points(const cv::Mat &view, uint_t n_bands = 4,
                                                   real_t dark_ratio = 0.6,
                                                   real_t min_share = 0.02) const;

    ///
    /// @brief The corners of the floor the camera sees, in world coordinates:
    /// far left, far right, near right, near left
    ///
    std::array<std::array<real_t, 2>, 4> footprint(real_t x, real_t y, real_t yaw) const;

  private:
    Config config_;
    std::shared_ptr<const FloorImage> floor_;
    PoseSource pose_;
    std::shared_ptr<backends::CameraBackendBase> backend_;
    uint_t frame_index_{0};
    cv::Mat image_;
};

} // namespace sensors
} // namespace bitsim

#endif
#endif // BITSIM_SENSORS_DOWNWARD_CAMERA_H
