#include "bitsim/bitsim_config.h"

#ifdef BITSIM_OPENCV

#include "bitsim/sensors/pinhole_camera.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace bitsim
{
namespace sensors
{

namespace
{
const real_t DEG = consts::maths::PI / 180.0;

// A ray this close to horizontal never meets the floor
const real_t HORIZONTAL = 1.0e-12;
} // namespace

void PinholeCamera::Config::read(const nlohmann::json &j)
{
    image_width = j.value("image_width", image_width);
    image_height = j.value("image_height", image_height);
    field_of_view = j.value("field_of_view", field_of_view / DEG) * DEG;
    forward = j.value("forward", forward);
    left = j.value("left", left);
    height = j.value("height", height);
    tilt = j.value("tilt", tilt / DEG) * DEG;
    yaw = j.value("yaw", yaw / DEG) * DEG;
    sky = j.value("sky", sky);
    update_rate = j.value("update_rate", update_rate);
}

const std::string PinholeCamera::SENSOR_TYPE = "PinholeCamera";

PinholeCamera::PinholeCamera() : PinholeCamera(Config()) {}

PinholeCamera::PinholeCamera(const Config &config, const std::string &name)
    : SensorBase(SENSOR_TYPE, name), config_(config)
{
    const auto &c = config_;
    if (c.image_width == 0 || c.image_height == 0)
    {
        throw std::logic_error("PinholeCamera needs an image of positive size");
    }
    if (c.field_of_view <= 0.0 || c.field_of_view >= consts::maths::PI)
    {
        throw std::logic_error("PinholeCamera needs a field of view in (0, pi)");
    }
    if (c.height <= 0.0)
    {
        throw std::logic_error("PinholeCamera needs to be above the floor");
    }
    if (c.tilt < 0.0 || c.tilt > 0.5 * consts::maths::PI + HORIZONTAL)
    {
        throw std::logic_error("PinholeCamera needs a tilt in [0, pi/2]");
    }
    if (c.sky < 0.0 || c.sky > 1.0)
    {
        throw std::logic_error("PinholeCamera needs a sky brightness in [0, 1]");
    }
    if (c.update_rate <= 0.0)
    {
        throw std::logic_error("PinholeCamera needs a positive update rate");
    }
    set_update_rate(c.update_rate);

    focal_ = 0.5 * c.image_width / std::tan(0.5 * c.field_of_view);

    // Looking ahead, the camera's x (right), y (down) and z (the optical axis) are the robot's -y,
    // -z and x. Then the camera tilts down, about the robot's y, and turns left, about its z
    const cv::Matx33d ahead(0, 0, 1, -1, 0, 0, 0, -1, 0);
    const real_t ct = std::cos(c.tilt);
    const real_t st = std::sin(c.tilt);
    const cv::Matx33d tilt(ct, 0, st, 0, 1, 0, -st, 0, ct);
    const real_t cy = std::cos(c.yaw);
    const real_t sy = std::sin(c.yaw);
    const cv::Matx33d turn(cy, -sy, 0, sy, cy, 0, 0, 0, 1);
    rotation_ = turn * tilt * ahead;
    position_ = cv::Vec3d(c.forward, c.left, c.height);
}

void PinholeCamera::init()
{
    values_.assign(config_.image_width * config_.image_height, config_.sky);
    image_.release();
    enable();
}

const std::vector<real_t> &PinholeCamera::read_values()
{
    if (!floor_)
    {
        throw std::logic_error("PinholeCamera " + sensor_name() +
                               " has no floor to look at: call set_floor first");
    }
    if (!pose_)
    {
        throw std::logic_error("PinholeCamera " + sensor_name() +
                               " does not know where the robot is: call set_pose first");
    }
    const auto [x, y, yaw] = pose_();
    image_ = view(*floor_, x, y, yaw);

    cv::Mat gray;
    if (image_.channels() == 3)
    {
        cv::cvtColor(image_, gray, cv::COLOR_BGR2GRAY);
    }
    else
    {
        gray = image_;
    }
    values_.resize(gray.total());
    std::size_t k = 0;
    for (int r = 0; r < gray.rows; ++r)
    {
        const uchar *row = gray.ptr<uchar>(r);
        for (int c = 0; c < gray.cols; ++c)
        {
            values_[k++] = row[c] / 255.0;
        }
    }
    return values_;
}

cv::Vec3d PinholeCamera::ray_(real_t column, real_t row) const
{
    // Pixel centres are at whole numbers, and the optical axis goes through the middle
    const real_t cx = 0.5 * (config_.image_width - 1.0);
    const real_t cy = 0.5 * (config_.image_height - 1.0);
    return rotation_ * cv::Vec3d((column - cx) / focal_, (row - cy) / focal_, 1.0);
}

std::optional<std::array<real_t, 2>> PinholeCamera::to_robot(real_t column, real_t row) const
{
    const cv::Vec3d d = ray_(column, row);
    if (d[2] > -HORIZONTAL)
    {
        return std::nullopt;
    }
    const real_t s = -position_[2] / d[2];
    return std::array<real_t, 2>{position_[0] + s * d[0], position_[1] + s * d[1]};
}

std::optional<std::array<real_t, 2>> PinholeCamera::to_pixel(real_t forward, real_t left) const
{
    const cv::Vec3d q = rotation_.t() * (cv::Vec3d(forward, left, 0.0) - position_);
    if (q[2] <= HORIZONTAL)
    {
        return std::nullopt;
    }
    const real_t cx = 0.5 * (config_.image_width - 1.0);
    const real_t cy = 0.5 * (config_.image_height - 1.0);
    return std::array<real_t, 2>{focal_ * q[0] / q[2] + cx, focal_ * q[1] / q[2] + cy};
}

real_t PinholeCamera::horizon_row() const noexcept
{
    // A ray points down where cos(tilt) (row - cy) / f + sin(tilt) > 0
    const real_t c = std::cos(config_.tilt);
    if (c < HORIZONTAL)
    {
        return -std::numeric_limits<real_t>::infinity();
    }
    const real_t cy = 0.5 * (config_.image_height - 1.0);
    return cy - focal_ * std::sin(config_.tilt) / c;
}

cv::Matx33d PinholeCamera::robot_to_image_() const
{
    // A point (forward, left, 0) of the floor is at R^T (point - position) in the camera's frame
    const cv::Matx33d rt = rotation_.t();
    const cv::Vec3d t = -(rt * position_);
    const cv::Matx33d extrinsic(rt(0, 0), rt(0, 1), t[0], rt(1, 0), rt(1, 1), t[1], rt(2, 0),
                                rt(2, 1), t[2]);
    const real_t cx = 0.5 * (config_.image_width - 1.0);
    const real_t cy = 0.5 * (config_.image_height - 1.0);
    const cv::Matx33d intrinsic(focal_, 0, cx, 0, focal_, cy, 0, 0, 1);
    return intrinsic * extrinsic;
}

cv::Mat PinholeCamera::view(const FloorImage &floor, real_t x, real_t y, real_t yaw) const
{
    // The floor's pixels to the world, as FloorImage::to_world
    const real_t m = floor.metres_per_pixel();
    const cv::Matx33d pixel_to_world(m, 0, 0.5 * m - 0.5 * floor.width(), 0, -m,
                                     0.5 * floor.height() - 0.5 * m, 0, 0, 1);
    // The world to the robot's frame: forward and to the left of (x, y), heading yaw
    const real_t c = std::cos(yaw);
    const real_t s = std::sin(yaw);
    const cv::Matx33d world_to_robot(c, s, -(c * x + s * y), -s, c, s * x - c * y, 0, 0, 1);
    const cv::Matx33d floor_to_image = robot_to_image_() * world_to_robot * pixel_to_world;

    const int width = static_cast<int>(config_.image_width);
    const int height = static_cast<int>(config_.image_height);
    const cv::Scalar sky = cv::Scalar::all(std::round(255.0 * config_.sky));
    cv::Mat image;
    cv::warpPerspective(floor.image(), image, floor_to_image, cv::Size(width, height),
                        cv::INTER_LINEAR, cv::BORDER_CONSTANT, sky);

    // The rows on or above the horizon map to the floor behind the camera: they see the sky
    const real_t horizon = horizon_row();
    const int first_floor_row = std::clamp(static_cast<int>(std::floor(horizon)) + 1, 0, height);
    if (first_floor_row > 0)
    {
        image(cv::Rect(0, 0, width, first_floor_row)).setTo(sky);
    }
    return image;
}

std::vector<std::array<real_t, 2>> PinholeCamera::line_points(const cv::Mat &view, uint_t n_bands,
                                                              real_t dark_ratio,
                                                              real_t min_share) const
{
    std::vector<std::array<real_t, 2>> points;
    const int first = std::clamp(static_cast<int>(std::floor(horizon_row())) + 1, 0, view.rows);
    if (n_bands == 0 || first >= view.rows)
    {
        return points;
    }
    cv::Mat gray;
    if (view.channels() == 3)
    {
        cv::cvtColor(view, gray, cv::COLOR_BGR2GRAY);
    }
    else
    {
        gray = view;
    }
    const cv::Mat floor = gray.rowRange(first, gray.rows);
    double brightest = 0.0;
    cv::minMaxLoc(floor, nullptr, &brightest);
    cv::Mat dark;
    cv::threshold(floor, dark, dark_ratio * brightest, 255, cv::THRESH_BINARY_INV);

    const int rows = dark.rows / static_cast<int>(n_bands);
    if (rows == 0)
    {
        return points;
    }
    for (uint_t b = 0; b < n_bands; ++b)
    {
        const cv::Rect band(0, static_cast<int>(b) * rows, dark.cols, rows);
        const cv::Moments moments = cv::moments(dark(band), true);
        if (moments.m00 < min_share * band.area())
        {
            continue;
        }
        if (const auto p =
                to_robot(moments.m10 / moments.m00, first + band.y + moments.m01 / moments.m00))
        {
            points.push_back(*p);
        }
    }
    return points;
}

} // namespace sensors
} // namespace bitsim

#endif
