#include "bitsim/bitsim_config.h"

#ifdef BITSIM_OPENCV

#include "bitsim/sensors/pinhole_camera.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace bitsim
{
namespace sensors
{

namespace
{
const real_t DEG = consts::maths::PI / 180.0;

cv::Matx33d to_cv_matrix(const RealMat3d &m)
{
    return cv::Matx33d(m(0, 0), m(0, 1), m(0, 2), m(1, 0), m(1, 1), m(1, 2), m(2, 0), m(2, 1),
                       m(2, 2));
}
} // namespace

const std::string PinholeCamera::SENSOR_TYPE = "PinholeCamera";

void PinholeCamera::Config::read(const nlohmann::json &j)
{
    image_width = j.value("image_width", image_width);
    image_height = j.value("image_height", image_height);
    field_of_view = j.value("field_of_view", field_of_view / DEG) * DEG;
    forward = j.value("forward", forward);
    left = j.value("left", left);
    up = j.value("up", up);
    yaw = j.value("yaw", yaw / DEG) * DEG;
    tilt = j.value("tilt", tilt / DEG) * DEG;
    roll = j.value("roll", roll / DEG) * DEG;
    sky = j.value("sky", sky);
    update_rate = j.value("update_rate", update_rate);
}

void PinholeCamera::validate_config(const Config &c)
{
    if (c.image_width == 0 || c.image_height == 0)
    {
        throw std::logic_error("PinholeCamera needs an image of positive size");
    }
    if (c.field_of_view <= 0.0 || c.field_of_view >= consts::maths::PI)
    {
        throw std::logic_error("PinholeCamera needs a field of view in (0, pi)");
    }
    if (std::abs(c.tilt) > 0.5 * consts::maths::PI + 1.0e-12)
    {
        throw std::logic_error("PinholeCamera needs a tilt in [-pi/2, pi/2]");
    }
    if (c.sky < 0.0 || c.sky > 1.0)
    {
        throw std::logic_error("PinholeCamera needs a sky brightness in [0, 1]");
    }
    if (c.update_rate <= 0.0)
    {
        throw std::logic_error("PinholeCamera needs a positive update rate");
    }
}

PinholeCameraModel PinholeCamera::make_model_(const Config &c)
{
    validate_config(c);
    return PinholeCameraModel(
        c.image_width, c.image_height, c.field_of_view,
        PinholeCameraModel::mount_from(c.forward, c.left, c.up, c.yaw, c.tilt, c.roll));
}

PinholeCamera::PinholeCamera() : PinholeCamera(Config()) {}

PinholeCamera::PinholeCamera(const Config &config, const std::string &name)
    : SensorBase(SENSOR_TYPE, name), config_(config), model_(make_model_(config))
{
    set_update_rate(config_.update_rate);
}

void PinholeCamera::init()
{
    values_.assign(config_.image_width * config_.image_height, config_.sky);
    image_.release();
    enable();
}

void PinholeCamera::check_can_read_() const
{
    if (!floor_)
    {
        throw std::logic_error("PinholeCamera " + sensor_name() +
                               " has no floor to look at: call set_floor first");
    }
    if (!pose_)
    {
        throw std::logic_error("PinholeCamera " + sensor_name() +
                               " does not know where its body is: call set_pose first");
    }
}

const std::vector<real_t> &PinholeCamera::read_values()
{
    check_can_read_();
    image_ = view(*floor_, pose_());

    auto gray = cv::Mat();
    if (image_.channels() == 3)
    {
        cv::cvtColor(image_, gray, cv::COLOR_BGR2GRAY);
    }
    else
    {
        gray = image_;
    }
    values_.resize(gray.total());
    auto k = uint_t{0};
    for (auto r = 0; r < gray.rows; ++r)
    {
        const uchar *row = gray.ptr<uchar>(r);
        for (auto c = 0; c < gray.cols; ++c)
        {
            values_[k++] = row[c] / 255.0;
        }
    }
    return values_;
}

cv::Mat PinholeCamera::view(const FloorImage &floor, const geometry::Pose &body) const
{
    // The floor's pixels to the world, as FloorImage::to_world
    const auto m = floor.metres_per_pixel();
    const auto pixel_to_world = cv::Matx33d(m, 0, 0.5 * m - 0.5 * floor.width(), 0, -m,
                                            0.5 * floor.height() - 0.5 * m, 0, 0, 1);
    const auto floor_to_image = to_cv_matrix(model_.floor_to_image(body)) * pixel_to_world;

    const auto width = static_cast<int>(config_.image_width);
    const auto height = static_cast<int>(config_.image_height);
    const auto sky = cv::Scalar::all(std::round(255.0 * config_.sky));
    auto image = cv::Mat();
    cv::warpPerspective(floor.image(), image, floor_to_image, cv::Size(width, height),
                        cv::INTER_LINEAR, cv::BORDER_CONSTANT, sky);

    // The homography also maps the floor behind the camera to the pixels above the horizon:
    // they see the sky
    auto no_floor = cv::Mat();
    cv::bitwise_not(floor_mask(model_, body), no_floor);
    image.setTo(sky, no_floor);
    return image;
}

cv::Mat floor_mask(const PinholeCameraModel &model, const geometry::Pose &body)
{
    const auto width = static_cast<int>(model.image_width());
    const auto height = static_cast<int>(model.image_height());
    auto mask = cv::Mat(height, width, CV_8UC1, cv::Scalar(0));
    const auto h = model.horizon(body);
    for (auto r = 0; r < height; ++r)
    {
        // Along a row a column + (b row + c) changes sign once, at most
        const auto offset = h.b * r + h.c;
        auto first = 0;
        auto last = width - 1;
        if (h.a != 0.0)
        {
            // where the sign changes, kept near the image so that it fits in an int
            const auto edge = std::clamp(-offset / h.a, -2.0, width + 1.0);
            if (h.a > 0.0)
            {
                first = std::max(first, static_cast<int>(std::floor(edge)) + 1);
            }
            else
            {
                last = std::min(last, static_cast<int>(std::ceil(edge)) - 1);
            }
        }
        else if (offset <= 0.0)
        {
            continue;
        }
        if (first <= last)
        {
            mask.row(r).colRange(first, last + 1).setTo(255);
        }
    }
    return mask;
}

} // namespace sensors
} // namespace bitsim

#endif
