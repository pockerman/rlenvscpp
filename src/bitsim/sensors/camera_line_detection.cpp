#include "bitsim/bitsim_config.h"

#ifdef BITSIM_OPENCV

#include "bitsim/sensors/camera_line_detection.h"

#include "bitsim/sensors/pinhole_camera.h"

#include <opencv2/imgproc.hpp>

namespace bitsim
{
namespace sensors
{

std::vector<std::array<real_t, 2>> dark_line_points(const cv::Mat &image,
                                                    const PinholeCameraModel &model,
                                                    const geometry::Pose3D &body, uint_t n_bands,
                                                    real_t dark_ratio, real_t min_share)
{
    std::vector<std::array<real_t, 2>> points;
    const cv::Mat floor = floor_mask(model, body);
    if (n_bands == 0 || image.size() != floor.size())
    {
        return points;
    }
    cv::Mat gray;
    if (image.channels() == 3)
    {
        cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    }
    else
    {
        gray = image;
    }

    // The rows that see some floor
    int first = -1;
    int last = -1;
    for (int r = 0; r < floor.rows; ++r)
    {
        if (cv::countNonZero(floor.row(r)) > 0)
        {
            first = first < 0 ? r : first;
            last = r;
        }
    }
    if (first < 0)
    {
        return points;
    }

    double brightest = 0.0;
    cv::minMaxLoc(gray, nullptr, &brightest, nullptr, nullptr, floor);
    cv::Mat dark;
    cv::threshold(gray, dark, dark_ratio * brightest, 255, cv::THRESH_BINARY_INV);
    cv::bitwise_and(dark, floor, dark);

    const int rows = (last - first + 1) / static_cast<int>(n_bands);
    if (rows == 0)
    {
        return points;
    }
    for (uint_t b = 0; b < n_bands; ++b)
    {
        const cv::Rect band(0, first + static_cast<int>(b) * rows, dark.cols, rows);
        const cv::Moments moments = cv::moments(dark(band), true);
        if (moments.m00 == 0.0 || moments.m00 < min_share * cv::countNonZero(floor(band)))
        {
            continue;
        }
        if (const auto p = model.floor_point(moments.m10 / moments.m00,
                                             band.y + moments.m01 / moments.m00, body))
        {
            points.push_back({p->x(), p->y()});
        }
    }
    return points;
}

} // namespace sensors
} // namespace bitsim

#endif
