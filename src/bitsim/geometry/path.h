#ifndef BITSIM_GEOMETRY_PATH_H
#define BITSIM_GEOMETRY_PATH_H

/**
 * \file
 * \brief Straight segments in the plane, and paths made of them: how long they are, and how
 * far a point is from them.
 */

#include "bitsim/bitsim_types.h"
#include "bitsim/geometry/geom_point.h"

#include <array>
#include <vector>

namespace bitsim
{
namespace geometry
{

///
/// @brief A straight segment in the plane, from a to b
///
struct Segment
{
    using Point = GeomPoint<2>; ///< x and y [m], as the planning classes have them

    Point a{0.0, 0.0};
    Point b{0.0, 0.0};

    ///
    /// @brief [m] from a to b
    ///
    real_t length() const;

    ///
    /// @brief The point halfway between a and b
    ///
    Point middle() const;

    ///
    /// @brief [rad] the direction from a to b, counterclockwise from x
    ///
    real_t heading() const;

    ///
    /// @brief The point of the segment nearest to p; a if a and b are the same point
    ///
    Point closest_point(const Point &p) const;

    ///
    /// @brief [m] from p to the nearest point of the segment
    ///
    real_t distance(const Point &p) const;
};

/**
 * @class Path
 * @brief A path in the plane: segments in order, such as the sides of a track or the legs of a
 * route. One need not start where the one before it ends.
 */
class Path
{
  public:
    using Point = Segment::Point;

    ///
    /// @brief The segment of the path nearest to a point, and how far the point is from it
    ///
    struct Nearest
    {
        uint_t segment{0};    ///< its index
        real_t distance{0.0}; ///< [m]
    };

    Path() = default;
    explicit Path(std::vector<Segment> segments) : segments_(std::move(segments)) {}

    ///
    /// @brief Add a segment at the end
    ///
    void add(const Segment &segment) { segments_.push_back(segment); }

    ///
    /// @brief The segment nearest to p: the first of them if several are as near
    /// \throws std::logic_error if the path is empty
    ///
    Nearest nearest(const Point &p) const;

    ///
    /// @brief [m] from p to the nearest segment; infinity if the path is empty
    ///
    real_t distance(const Point &p) const;

    ///
    /// @brief [m] the sum of the lengths of the segments
    ///
    real_t length() const;

    uint_t size() const noexcept { return segments_.size(); }
    bool empty() const noexcept { return segments_.empty(); }
    const Segment &operator[](uint_t i) const { return segments_[i]; }
    const std::vector<Segment> &segments() const noexcept { return segments_; }
    std::vector<Segment>::const_iterator begin() const noexcept { return segments_.begin(); }
    std::vector<Segment>::const_iterator end() const noexcept { return segments_.end(); }

  private:
    std::vector<Segment> segments_;
};

} // namespace geometry
} // namespace bitsim

#endif // BITSIM_GEOMETRY_PATH_H
