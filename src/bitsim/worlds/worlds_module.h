#ifndef BITSIM_WORLDS_WORLDS_MODULE_H
#define BITSIM_WORLDS_WORLDS_MODULE_H

/**
 * @defgroup bitsim_worlds bitsim::worlds
 * @brief The worlds robots move, plan and sense in.
 *
 * - WorldBase: what simulated sensors measure, the true state of the bodies, ray casts and the
 *   floor; CHRONO_World is a Chrono system as such a world. It needs Chrono;
 * - BoxWorld: a rectangle of the plane with axis-aligned box obstacles, a start and a goal. It
 *   builds a planning::OccupancyGrid for a grid planner, a planning::AdaptiveOccupancyMap for a
 *   mesh planner, or a point test for a sampling planner, and ray-casts the ranges a sensor would
 *   measure;
 * - setup_chrono_system(), use_quick_chrono_solver() and add_chrono_ground(): the Chrono system
 *   and the ground most simulations of a robot on a floor start from. They need Chrono;
 * - CHRONO_LineFollowingWorld: a track drawn on a Chrono floor, boxes standing on it, and a
 *   CHRONO_DiffDriveRobot that follows the line. It needs Chrono and OpenCV.
 */

namespace bitsim
{
///
/// @brief The worlds robots move, plan and sense in
///
namespace worlds
{
}
} // namespace bitsim

#endif // BITSIM_WORLDS_WORLDS_MODULE_H
