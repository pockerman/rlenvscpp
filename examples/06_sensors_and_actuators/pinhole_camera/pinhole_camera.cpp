// A pinhole camera on a small robot, looking at a line on the floor that bends to the left ahead
// of it. The same camera, at the same height, is tilted three ways: straight down, as a
// DownwardCamera looks, and forward at 45 and 20 degrees. For each the example prints how much
// of the floor it sees and how finely, and finds the line in its image. It writes the three
// images side by side to pinhole_camera_views.png.
//
// Usage: pinhole_camera

#include "bitsim/bitsim_config.h"

#ifdef BITSIM_OPENCV

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/sensors/downward_camera.h"
#include "bitsim/sensors/pinhole_camera.h"
#include "bitsim/utils/io/print_utils.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <cmath>
#include <iomanip>
#include <iostream>
#include <optional>
#include <string>
#include <vector>

namespace pinhole_camera
{

using bitsim::real_t;
using bitsim::sensors::FloorImage;
using bitsim::sensors::PinholeCamera;
using namespace bitsim::utils::io;

const real_t DEG = bitsim::consts::maths::PI / 180.0;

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
    PinholeCamera::Config c;
    c.image_width = 160;
    c.image_height = 120;
    c.field_of_view = 70.0 * DEG;
    c.height = 0.15;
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
    const real_t last = cam.config().image_width - 1.0;
    const auto left = cam.to_robot(0.0, r);
    const auto right = cam.to_robot(last, r);
    const auto middle = cam.to_robot(0.5 * last, r);
    if (!left || !right || !middle)
    {
        return std::nullopt;
    }
    return Row{(*middle)[0], (*left)[1] - (*right)[1]};
}

cv::Mat look(real_t tilt_degrees, const FloorImage &floor)
{
    const auto cam = camera(tilt_degrees);
    const real_t bottom = cam.config().image_height - 1.0;
    const real_t width = cam.config().image_width;

    print_title("Tilted " + std::to_string(static_cast<int>(tilt_degrees)) + " degrees down");
    const real_t horizon = cam.horizon_row();
    const bool sees_horizon = !std::isinf(horizon) && horizon >= 0.0;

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

    const cv::Mat image = cam.view(floor, 0.0, 0.0, 0.0);
    const auto points = cam.line_points(image, 6);
    std::cout << "  the line, ahead and to the left [m]:";
    if (points.empty())
    {
        std::cout << " not seen";
    }
    for (const auto &p : points)
    {
        std::cout << " (" << std::fixed << std::setprecision(2) << p[0] << ", " << clean(p[1])
                  << ")";
    }
    std::cout << "\n";

    return image;
}

void run()
{
    const auto floor = floor_with_line();
    std::cout << "A camera 15 cm above the floor, 70 degrees across, 160 x 120 pixels. The line\n"
                 "runs straight ahead for 0.4 m, then bends to the left.\n";
    std::vector<cv::Mat> views;
    const cv::Mat gap(120, 6, CV_8UC1, cv::Scalar(128));
    for (const real_t tilt : {90.0, 45.0, 20.0})
    {
        if (!views.empty())
        {
            views.push_back(gap);
        }
        views.push_back(look(tilt, floor));
    }
    cv::Mat side_by_side;
    cv::hconcat(views, side_by_side);
    cv::imwrite("pinhole_camera_views.png", side_by_side);
    std::cout << "\nwrote the three images, side by side, to pinhole_camera_views.png\n";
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
