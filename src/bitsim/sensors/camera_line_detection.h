#ifndef BITSIM_SENSORS_CAMERA_LINE_DETECTION_H
#define BITSIM_SENSORS_CAMERA_LINE_DETECTION_H

#include "bitsim/bitsim_config.h"

#ifdef BITSIM_OPENCV

#include "bitsim/bitsim_types.h"
#include "bitsim/geometry/pose3d.h"
#include "bitsim/sensors/pinhole_camera_model.h"

#include <opencv2/core.hpp>

#include <array>
#include <vector>

namespace bitsim
{
namespace sensors
{

///
/// @brief Where a dark line on the floor crosses an image that a camera took with its body at
/// pose, as a line follower looks for it.
///
/// The rows of the image that see the floor are cut into n_bands bands. In each band, the pixels
/// that see the floor and are darker than dark_ratio times the brightest of them are the line; if
/// they are at least min_share of the band's floor, their middle is taken back to the floor with
/// the model. The points are {x, y} in the world [m], the band at the top of the image first;
/// with the identity pose they are forward and to the left of the body.
///
/// It works for any pose: on a drone that rolls, the bands are still rows of the image, cut where
/// they see the floor.
///
std::vector<std::array<real_t, 2>> dark_line_points(const cv::Mat &image,
                                                    const PinholeCameraModel &model,
                                                    const geometry::Pose3D &body,
                                                    uint_t n_bands = 4, real_t dark_ratio = 0.6,
                                                    real_t min_share = 0.02);

} // namespace sensors
} // namespace bitsim

#endif
#endif // BITSIM_SENSORS_CAMERA_LINE_DETECTION_H
