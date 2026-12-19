#ifndef BITSIM_WORLDS_BOX_WORLD_H
#define BITSIM_WORLDS_BOX_WORLD_H

#include "bitsim/bitsim_types.h"
#include "bitsim/geometry/geom_point.h"
#include "bitsim/planning/adaptive_occupancy_map.h"
#include "bitsim/planning/occupancy_grid.h"

#include <array>
#include <vector>

namespace bitsim
{
namespace worlds
{

/**
 * @class BoxWorld
 * @ingroup bitsim_worlds
 * @brief A rectangular slice of the plane with axis-aligned box obstacles, a start and a goal.
 *
 * The world is the rectangle [0, width] x [0, height]. Its obstacles are axis-aligned boxes, such
 * as the shelves and the wall of a warehouse. A disc robot of radius robot_radius is planned as a
 * point by keeping its centre at least that far from every obstacle and from the outer walls.
 *
 * The same world drives a grid planner and a sampling planner, so the two share one map:
 * occupancy_grid() cuts it into cells with the obstacles grown by the robot's radius,
 * adaptive_map() does the same on a mesh that is fine only near the obstacles, and
 * is_free() tests a single point for a planner that samples the free space, such as RRT.
 */
class BoxWorld
{
  public:
    using Point = geometry::GeomPoint<2>;

    /// An axis-aligned box [x0, x1] x [y0, y1] [m]
    struct Box
    {
        real_t x0, y0, x1, y1;
    };

    /// What a range beam found: whether it struck anything within reach, and how far away
    struct RayHit
    {
        bool hit;        ///< false if the beam reached max_range without striking anything
        real_t distance; ///< the distance to the obstacle or wall, or max_range on a miss [m]
    };

    ///
    /// @param width The width of the world, along x [m]
    /// @param height The height, along y [m]
    /// @param obstacles The box obstacles [m]
    /// @param robot_radius The radius of the disc robot [m]
    /// @param start Where the robot starts [m]
    /// @param goal Where it has to go [m]
    ///
    BoxWorld(real_t width, real_t height, std::vector<Box> obstacles, real_t robot_radius,
             const Point &start, const Point &goal);

    real_t width() const noexcept { return width_; }
    real_t height() const noexcept { return height_; }
    real_t robot_radius() const noexcept { return robot_radius_; }
    const std::vector<Box> &obstacles() const noexcept { return obstacles_; }
    const Point &start() const noexcept { return start_; }
    const Point &goal() const noexcept { return goal_; }

    ///
    /// @brief True if a disc of the given radius centred at p touches no obstacle and no outer
    /// wall. The default radius is the robot's
    ///
    bool is_free(const Point &p) const { return is_free(p, robot_radius_); }
    bool is_free(const Point &p, real_t radius) const;

    ///
    /// @brief The world as a planning::OccupancyGrid of square cells, with the obstacles and the
    /// outer walls grown by margin so a point planner stays clear of them. The default margin is
    /// the robot's radius; a margin of zero gives the obstacles themselves
    ///
    planning::OccupancyGrid occupancy_grid(real_t cell_size) const
    {
        return occupancy_grid(cell_size, robot_radius_);
    }
    planning::OccupancyGrid occupancy_grid(real_t cell_size, real_t margin) const;

    ///
    /// @brief The world as an AdaptiveOccupancyMap: square root elements of root_size, split
    /// down to min_size where the edge of an obstacle or of the grown outer walls passes through
    /// them, with the obstacles and walls grown by margin as for occupancy_grid(). The default
    /// margin is the robot's radius
    ///
    planning::AdaptiveOccupancyMap adaptive_map(real_t root_size, real_t min_size) const
    {
        return adaptive_map(root_size, min_size, robot_radius_);
    }

    planning::AdaptiveOccupancyMap adaptive_map(real_t root_size, real_t min_size,
                                                real_t margin) const;

    ///
    /// @brief Cast a ray from origin in the direction angle (radians, measured from the x axis)
    /// and return the distance to the nearest obstacle or outer wall, capped at max_range. This
    /// is the ground truth a range sensor measures; add noise for a realistic scan
    ///
    RayHit ray_cast(const Point &origin, real_t angle, real_t max_range) const;

    ///
    /// @brief The warehouse of the grid_planning and rrt examples: 8 x 5 m, a 0.25 m robot, five
    /// shelves and a wall with a door, from (0.5, 0.5) to (7.5, 4.5)
    ///
    static BoxWorld warehouse();

  private:
    real_t width_;
    real_t height_;
    std::vector<Box> obstacles_;
    real_t robot_radius_;
    Point start_;
    Point goal_;
};

} // namespace worlds
} // namespace bitsim

#endif // BITSIM_WORLDS_BOX_WORLD_H
