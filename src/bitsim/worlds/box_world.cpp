#include "bitsim/worlds/box_world.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace bitsim
{
namespace worlds
{

BoxWorld::BoxWorld(real_t width, real_t height, std::vector<Box> obstacles, real_t robot_radius,
                   const Point &start, const Point &goal)
    : width_(width), height_(height), obstacles_(std::move(obstacles)), robot_radius_(robot_radius),
      start_(start), goal_(goal)
{
    if (width_ <= 0.0 || height_ <= 0.0)
    {
        throw std::invalid_argument("BoxWorld: width and height must be positive");
    }
    if (robot_radius_ < 0.0)
    {
        throw std::invalid_argument("BoxWorld: robot_radius must not be negative");
    }
}

bool BoxWorld::is_free(const Point &p, real_t radius) const
{
    if (p[0] < radius || p[0] > width_ - radius || p[1] < radius || p[1] > height_ - radius)
    {
        return false;
    }
    for (const auto &b : obstacles_)
    {
        // the distance from p to the box, zero inside it
        const real_t dx = std::max({b.x0 - p[0], 0.0, p[0] - b.x1});
        const real_t dy = std::max({b.y0 - p[1], 0.0, p[1] - b.y1});
        if (std::hypot(dx, dy) < radius)
        {
            return false;
        }
    }
    return true;
}

planning::OccupancyGrid BoxWorld::occupancy_grid(real_t cell_size, real_t margin) const
{
    planning::OccupancyGrid grid(static_cast<uint_t>(width_ / cell_size),
                                 static_cast<uint_t>(height_ / cell_size), cell_size);
    for (const auto &b : obstacles_)
    {
        grid.add_rectangle(b.x0 - margin, b.y0 - margin, b.x1 + margin, b.y1 + margin);
    }
    // the outer walls, grown inward by margin
    grid.add_rectangle(0.0, 0.0, width_, margin);
    grid.add_rectangle(0.0, height_ - margin, width_, height_);
    grid.add_rectangle(0.0, 0.0, margin, height_);
    grid.add_rectangle(width_ - margin, 0.0, width_, height_);
    return grid;
}

planning::AdaptiveOccupancyMap BoxWorld::adaptive_map(real_t root_size, real_t min_size,
                                                      real_t margin) const
{
    planning::AdaptiveOccupancyMap map(static_cast<uint_t>(width_ / root_size),
                                       static_cast<uint_t>(height_ / root_size), root_size,
                                       min_size);
    for (const auto &b : obstacles_)
    {
        map.add_rectangle(b.x0 - margin, b.y0 - margin, b.x1 + margin, b.y1 + margin);
    }
    // the outer walls, grown inward by margin
    map.add_rectangle(0.0, 0.0, width_, margin);
    map.add_rectangle(0.0, height_ - margin, width_, height_);
    map.add_rectangle(0.0, 0.0, margin, height_);
    map.add_rectangle(width_ - margin, 0.0, width_, height_);
    return map;
}

namespace
{
// The distance at which the ray origin + t*(dx, dy) first enters the box, if it does ahead of the
// origin; returns false otherwise
bool ray_enters_box(const BoxWorld::Point &o, real_t dx, real_t dy, const BoxWorld::Box &b,
                    real_t &t_entry)
{
    real_t tmin = -std::numeric_limits<real_t>::infinity();
    real_t tmax = std::numeric_limits<real_t>::infinity();
    if (dx != 0.0)
    {
        real_t t1 = (b.x0 - o[0]) / dx;
        real_t t2 = (b.x1 - o[0]) / dx;
        if (t1 > t2)
        {
            std::swap(t1, t2);
        }
        tmin = std::max(tmin, t1);
        tmax = std::min(tmax, t2);
    }
    else if (o[0] < b.x0 || o[0] > b.x1)
    {
        return false;
    }
    if (dy != 0.0)
    {
        real_t t1 = (b.y0 - o[1]) / dy;
        real_t t2 = (b.y1 - o[1]) / dy;
        if (t1 > t2)
        {
            std::swap(t1, t2);
        }
        tmin = std::max(tmin, t1);
        tmax = std::min(tmax, t2);
    }
    else if (o[1] < b.y0 || o[1] > b.y1)
    {
        return false;
    }
    if (tmax < std::max(tmin, 0.0))
    {
        return false; // the box is behind the ray or missed
    }
    t_entry = tmin > 0.0 ? tmin : tmax;
    return t_entry > 0.0;
}
} // namespace

BoxWorld::RayHit BoxWorld::ray_cast(const Point &origin, real_t angle, real_t max_range) const
{
    const real_t dx = std::cos(angle);
    const real_t dy = std::sin(angle);

    // the distance at which the ray leaves the world: a hit on an outer wall
    real_t best = std::numeric_limits<real_t>::infinity();
    if (dx > 0.0)
    {
        best = std::min(best, (width_ - origin[0]) / dx);
    }
    else if (dx < 0.0)
    {
        best = std::min(best, (0.0 - origin[0]) / dx);
    }
    if (dy > 0.0)
    {
        best = std::min(best, (height_ - origin[1]) / dy);
    }
    else if (dy < 0.0)
    {
        best = std::min(best, (0.0 - origin[1]) / dy);
    }

    for (const auto &b : obstacles_)
    {
        real_t t = 0.0;
        if (ray_enters_box(origin, dx, dy, b, t) && t < best)
        {
            best = t;
        }
    }

    if (best <= max_range)
    {
        return {true, best};
    }
    return {false, max_range};
}

BoxWorld BoxWorld::warehouse()
{
    const std::vector<Box> obstacles{
        {1.5, 1.0, 2.0, 4.0}, // a shelf
        {3.5, 0.0, 3.7, 3.0}, // a wall, with a door above it
        {3.5, 3.8, 3.7, 5.0}, // the rest of the wall
        {5.0, 1.5, 6.5, 2.0}, // a shelf
        {5.5, 3.0, 6.0, 4.5}, // a shelf
    };
    return BoxWorld(8.0, 5.0, obstacles, 0.25, {0.5, 0.5}, {7.5, 4.5});
}

} // namespace worlds
} // namespace bitsim
