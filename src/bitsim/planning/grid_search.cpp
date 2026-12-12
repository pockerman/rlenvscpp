#include "bitsim/planning/grid_search.h"

#include "bitsim/mesh/supercover.h"

#include <cmath>

namespace bitsim
{
namespace planning
{

namespace
{

// The distance between two cell centres [m]
real_t cell_distance(const OccupancyGrid &grid, const GridCell &a, const GridCell &b)
{
    return grid.cell_size() *
           std::hypot(static_cast<real_t>(a.col - b.col), static_cast<real_t>(a.row - b.row));
}

} // namespace

bool line_of_sight(const OccupancyGrid &grid, const GridCell &a, const GridCell &b)
{
    // Every cell the segment from a to b passes through must be free. Where the segment crosses
    // exactly through a shared corner, both cells that touch the corner must be free as well, so
    // the line never slips between two obstacles.
    return mesh::supercover(
        a, b, [&](const GridCell &c) { return grid.is_free(c); },
        [&](const GridCell &c1, const GridCell &c2)
        { return grid.is_free(c1) && grid.is_free(c2); });
}

SearchResult<GridCell> a_star_grid(const OccupancyGrid &grid, const GridCell &start,
                                   const GridCell &goal, bool diagonal, real_t weight)
{
    if (!grid.is_free(start) || !grid.is_free(goal))
    {
        return {};
    }
    const auto distance = [&grid](const GridCell &a, const GridCell &b)
    { return cell_distance(grid, a, b); };
    return a_star(
        start, goal, [&grid, diagonal](const GridCell &c) { return grid.neighbours(c, diagonal); },
        distance, distance, weight);
}

SearchResult<GridCell> bfs_grid(const OccupancyGrid &grid, const GridCell &start,
                                const GridCell &goal, bool diagonal)
{
    if (!grid.is_free(start) || !grid.is_free(goal))
    {
        return {};
    }
    return bfs(
        start, goal, [&grid, diagonal](const GridCell &c) { return grid.neighbours(c, diagonal); },
        [&grid](const GridCell &a, const GridCell &b) { return cell_distance(grid, a, b); });
}

SearchResult<GridCell> theta_star_grid(const OccupancyGrid &grid, const GridCell &start,
                                       const GridCell &goal)
{
    if (!grid.is_free(start) || !grid.is_free(goal))
    {
        return {};
    }
    const auto distance = [&grid](const GridCell &a, const GridCell &b)
    { return cell_distance(grid, a, b); };
    return theta_star(
        start, goal, [&grid](const GridCell &c) { return grid.neighbours(c, true); }, distance,
        distance,
        [&grid](const GridCell &a, const GridCell &b) { return line_of_sight(grid, a, b); });
}

} // namespace planning
} // namespace bitsim
