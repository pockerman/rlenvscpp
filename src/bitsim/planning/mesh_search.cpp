#include "bitsim/planning/mesh_search.h"

#include "bitsim/planning/graph_search.h"

#include <algorithm>
#include <cmath>

namespace bitsim
{
namespace planning
{

namespace
{
using mesh::Point;

real_t distance(const Point &a, const Point &b) { return std::hypot(a[0] - b[0], a[1] - b[1]); }

// The path from the elements: the start, their centres and the goal, with the centre of the
// start's or the goal's element left out where the end can see past it
MeshPath make_path(const AdaptiveOccupancyMap &map, const Point &start, const Point &goal,
                   std::vector<uint_t> elements, uint_t n_expanded)
{
    MeshPath path;
    path.found = true;
    path.n_expanded = n_expanded;
    path.elements = std::move(elements);

    std::vector<Point> centres;
    for (const uint_t e : path.elements)
    {
        centres.push_back(map.mesh().centre(e));
    }
    // each segment is safe as it is: from an end to the centre of its own element inside that
    // element, and between centres across a side or, for Theta*, checked for line of sight.
    // The shortcuts are checked too
    std::size_t first = 0;
    std::size_t end = centres.size();
    if (map.line_of_sight(start, end > 1 ? centres[1] : goal))
    {
        first = 1;
    }
    if (end > first && map.line_of_sight(end - 1 > first ? centres[end - 2] : start, goal))
    {
        end -= 1;
    }
    path.points.push_back(start);
    path.points.insert(path.points.end(), centres.begin() + first, centres.begin() + end);
    path.points.push_back(goal);
    for (std::size_t i = 1; i < path.points.size(); ++i)
    {
        path.length += distance(path.points[i - 1], path.points[i]);
    }
    return path;
}

// The path from what the search found: none, with the count of elements expanded, if it found
// nothing
MeshPath to_mesh_path(const AdaptiveOccupancyMap &map, const Point &start, const Point &goal,
                      const SearchResult<uint_t> &result)
{
    if (!result.found)
    {
        MeshPath path;
        path.n_expanded = result.n_expanded;
        return path;
    }
    return make_path(map, start, goal, result.path, result.n_expanded);
}
} // namespace

MeshPath a_star_mesh(const AdaptiveOccupancyMap &map, const mesh::Point &start,
                     const mesh::Point &goal, real_t weight)
{
    const uint_t s = map.find_element(start);
    const uint_t g = map.find_element(goal);
    if (!map.is_free(s) || !map.is_free(g))
    {
        return {};
    }
    const mesh::QuadMesh &mesh = map.mesh();
    const auto centre_distance = [&mesh](uint_t a, uint_t b)
    { return distance(mesh.centre(a), mesh.centre(b)); };
    return to_mesh_path(map, start, goal,
                        a_star<uint_t>(
                            s, g, [&map](uint_t e) { return map.neighbours(e); }, centre_distance,
                            centre_distance, weight));
}

MeshPath bfs_mesh(const AdaptiveOccupancyMap &map, const mesh::Point &start,
                  const mesh::Point &goal)
{
    const uint_t s = map.find_element(start);
    const uint_t g = map.find_element(goal);
    if (!map.is_free(s) || !map.is_free(g))
    {
        return {};
    }
    const mesh::QuadMesh &mesh = map.mesh();
    return to_mesh_path(map, start, goal,
                        bfs<uint_t>(
                            s, g, [&map](uint_t e) { return map.neighbours(e); },
                            [&mesh](uint_t a, uint_t b)
                            { return distance(mesh.centre(a), mesh.centre(b)); }));
}

MeshPath theta_star_mesh(const AdaptiveOccupancyMap &map, const mesh::Point &start,
                         const mesh::Point &goal)
{
    const uint_t s = map.find_element(start);
    const uint_t g = map.find_element(goal);
    if (!map.is_free(s) || !map.is_free(g))
    {
        return {};
    }
    const mesh::QuadMesh &mesh = map.mesh();
    const auto centre_distance = [&mesh](uint_t a, uint_t b)
    { return distance(mesh.centre(a), mesh.centre(b)); };
    return to_mesh_path(map, start, goal,
                        theta_star<uint_t>(
                            s, g, [&map](uint_t e) { return map.neighbours(e); }, centre_distance,
                            centre_distance,
                            [&map, &mesh](uint_t a, uint_t b)
                            { return map.line_of_sight(mesh.centre(a), mesh.centre(b)); }));
}

} // namespace planning
} // namespace bitsim
