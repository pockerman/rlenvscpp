// A pinhole camera on a small robot, looking at a line on the floor that bends to the left ahead
// of it. The same camera, at the same height, is tilted three ways: straight down, as a
// DownwardCamera looks, and forward at 45 and 20 degrees. For each the example prints how much
// of the floor it sees and how finely, and finds the line in its image. Then the camera goes on a
// drone 1.5 m up that rolls, and the horizon slants. It writes the four images side by side to
// pinhole_camera_views.png.
//
// Usage: pinhole_camera

#include "bitsim/bitsim_config.h"

#ifdef BITSIM_OPENCV

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/geometry/pose.h"
#include "bitsim/sensors/camera_line_detection.h"
#include "bitsim/sensors/downward_camera.h"
#include "bitsim/sensors/pinhole_camera.h"
#include "bitsim/utils/io/print_utils.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <optional>
#include <string>
#include <vector>

namespace pinhole_camera
{

using bitsim::real_t;
using bitsim::RealColVec3d;
using bitsim::geometry::Pose;
using bitsim::sensors::FloorImage;
using bitsim::sensors::PinholeCamera;
using namespace bitsim::utils::io;

const auto DEG = bitsim::consts::maths::PI / 180.0;

// The line: straight for the first 0.4 m, then bending to the left, 3 cm wide
real_t line_y(real_t x) { return x < 0.4 ? 0.0 : 0.5 * (1.0 - std::cos((x - 0.4) / 1.0)); }

FloorImage floor_with_line()
{
    return FloorImage::draw(8.0, 8.0, 0.0025,
                            [](real_t x, real_t y)
                            { return x > -0.5 && std::abs(y - line_y(x)) < 0.015; });
}

// The camera of a small robot: 160 x 120 pixels, 70 degrees across, 15 cm above the floor and
// 10 cm ahead of the axle, tilted as asked
PinholeCamera camera(real_t tilt_degrees)
{
    auto c = PinholeCamera::Config();
    c.image_width = 160;
    c.image_height = 120;
    c.field_of_view = 70.0 * DEG;
    c.up = 0.15;
    c.forward = 0.1;
    c.tilt = tilt_degrees * DEG;
    return PinholeCamera(c);
}

// How much floor a row of the image covers across the robot, and how far ahead its middle is
struct Row
{
    real_t ahead;
    real_t across;
};

std::optional<Row> row(const PinholeCamera &cam, real_t r)
{
    // On the ground the robot's frame is the world's, at the origin
    const auto &model = cam.model();
    const auto last = model.image_width() - 1.0;
    const auto left = model.floor_point(0.0, r, Pose());
    const auto right = model.floor_point(last, r, Pose());
    const auto middle = model.floor_point(0.5 * last, r, Pose());
    if (!left || !right || !middle)
    {
        return std::nullopt;
    }
    return Row{middle->x(), left->y() - right->y()};
}

void print_line(const std::vector<std::array<real_t, 2>> &points, const std::string &where)
{
    std::cout << "  the line, " << where << " [m]:";
    if (points.empty())
    {
        std::cout << " not seen";
    }
    for (const auto &p : points)
    {
        std::cout << " (" << std::fixed << std::setprecision(2) << clean(p[0]) << ", "
                  << clean(p[1]) << ")";
    }
    std::cout << "\n";
}

cv::Mat look(real_t tilt_degrees, const FloorImage &floor)
{
    const auto cam = camera(tilt_degrees);
    const auto bottom = cam.config().image_height - 1.0;
    const auto width = static_cast<real_t>(cam.config().image_width);

    print_title("Tilted " + std::to_string(static_cast<int>(tilt_degrees)) + " degrees down");
    // Without roll the horizon is a row, -c / b
    const auto h = cam.model().horizon(Pose());
    const bool sees_horizon = h.b != 0.0 && -h.c / h.b >= 0.0;
    const auto horizon = sees_horizon ? -h.c / h.b : 0.0;

    // The bottom row of the image, and the top row; or, if the horizon is in the image, a row 10
    // pixels below it: the rows next to the horizon see the floor all the way to infinity
    const auto near = row(cam, bottom);
    print_number("nearest floor seen [m]", near->ahead);
    print_number("width seen there [m]", near->across);
    print_number("one pixel there [mm]", 1000.0 * near->across / width);
    if (sees_horizon)
    {
        print_number("horizon row", horizon);
        const auto far = row(cam, std::floor(horizon) + 10.0);
        print_number("10 rows below it [m]", far->ahead);
        print_number("width seen there [m]", far->across);
        print_number("one pixel there [mm]", 1000.0 * far->across / width);
    }
    else
    {
        const auto far = row(cam, 0.0);
        print_number("furthest floor seen [m]", far->ahead);
        print_number("width seen there [m]", far->across);
        print_number("one pixel there [mm]", 1000.0 * far->across / width);
    }

    const auto image = cam.view(floor, Pose());
    print_line(bitsim::sensors::dark_line_points(image, cam.model(), Pose(), 6),
               "ahead and to the left");

    return image;
}

// The 20 degree camera on a drone 1.5 m up, over the start of the line, heading along it, rolled
// 15 degrees to its right, right side down
cv::Mat from_a_drone(const FloorImage &floor)
{
    const auto cam = camera(20.0);
    const auto drone =
        Pose::from_yaw_pitch_roll(RealColVec3d(-0.4, 0.0, 1.5), 0.0, 0.0, 15.0 * DEG);

    print_title("On a drone 1.5 m up, rolled 15 degrees");
    const auto h = cam.model().horizon(drone);
    print_number("horizon slant [deg]", std::atan2(-h.a, h.b) / DEG);
    print_number("horizon row, left edge", -h.c / h.b);
    const auto last = cam.config().image_width - 1.0;
    print_number("horizon row, right edge", -(h.a * last + h.c) / h.b);
    const auto middle =
        cam.model().floor_point(0.5 * last, 0.5 * (cam.config().image_height - 1.0), drone);
    print_number("middle of the image, x [m]", middle->x());
    print_number("middle of the image, y [m]", middle->y());

    const auto image = cam.view(floor, drone);
    print_line(bitsim::sensors::dark_line_points(image, cam.model(), drone, 6), "in the world");
    return image;
}

void run()
{
    const auto floor = floor_with_line();
    std::cout << "A camera 15 cm above the floor, 70 degrees across, 160 x 120 pixels. The line\n"
                 "runs straight ahead for 0.4 m, then bends to the left.\n";
    std::vector<cv::Mat> views;
    const auto gap = cv::Mat(120, 6, CV_8UC1, cv::Scalar(128));
    for (const auto tilt : {90.0, 45.0, 20.0})
    {
        if (!views.empty())
        {
            views.push_back(gap);
        }
        views.push_back(look(tilt, floor));
    }
    views.push_back(gap);
    views.push_back(from_a_drone(floor));
    auto side_by_side = cv::Mat();
    cv::hconcat(views, side_by_side);
    cv::imwrite("pinhole_camera_views.png", side_by_side);
    std::cout << "\nwrote the four images, side by side, to pinhole_camera_views.png\n";
}

} // namespace pinhole_camera

int main()
{
    pinhole_camera::run();
    return 0;
}

#else

#include <iostream>

int main()
{
    std::cout << "This example needs bitsim built with ENABLE_OPENCV=ON\n";
    return 0;
}

#endif
