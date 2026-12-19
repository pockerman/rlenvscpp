// Planning a path across a warehouse on a mesh that is fine only near the obstacles. A uniform
// grid needs small cells everywhere to resolve the door in the wall; an adaptive mesh starts from
// 1 m elements and splits only those that an obstacle's edge passes through, down to the same
// 12.5 cm. The example builds both maps of the same warehouse, runs A* and Theta* on each, and
// compares how many cells they have, how long the paths are and how much work the searches do.
//
// The warehouse is bitsim::worlds::BoxWorld::warehouse(), shared with the grid_planning and
// rrt examples.
//
// Usage: adaptive_mesh_planning

#include "bitsim/bitsim_types.h"
#include "bitsim/mesh/quad_mesh.h"
#include "bitsim/planning/adaptive_occupancy_map.h"
#include "bitsim/planning/grid_search.h"
#include "bitsim/planning/mesh_search.h"
#include "bitsim/planning/occupancy_grid.h"
#include "bitsim/utils/io/print_utils.h"
#include "bitsim/worlds/box_world.h"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

namespace adaptive_mesh_planning
{

using bitsim::real_t;
using bitsim::uint_t;
using bitsim::mesh::Point;
using namespace bitsim::planning;
using bitsim::worlds::BoxWorld;

const real_t ROOT = 1.0;   // the side of the root elements of the mesh [m]
const real_t FINE = 0.125; // the finest elements, and the cells of the uniform grid [m]

// The length of a path from start through the centres of the cells to goal [m], as a MeshPath
// measures it, so the two maps compare fairly
real_t grid_path_length(const OccupancyGrid &grid, const Point &start, const Point &goal,
                        const std::vector<GridCell> &cells)
{
    std::vector<Point> points{start};
    for (const GridCell &c : cells)
    {
        points.push_back(grid.to_world(c));
    }
    points.push_back(goal);
    real_t length = 0.0;
    for (std::size_t i = 1; i < points.size(); ++i)
    {
        length += std::hypot(points[i][0] - points[i - 1][0], points[i][1] - points[i - 1][1]);
    }
    return length;
}

// Whether the point is within half a character of the path
bool near_path(const std::vector<Point> &points, const Point &p)
{
    for (std::size_t i = 1; i < points.size(); ++i)
    {
        const Point &a = points[i - 1];
        const Point &b = points[i];
        const real_t dx = b[0] - a[0];
        const real_t dy = b[1] - a[1];
        const real_t length2 = dx * dx + dy * dy;
        real_t t = length2 > 0.0 ? ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length2 : 0.0;
        t = t < 0.0 ? 0.0 : (t > 1.0 ? 1.0 : t);
        // a character is FINE wide and 2 FINE high
        const real_t ex = (a[0] + t * dx - p[0]) / FINE;
        const real_t ey = (a[1] + t * dy - p[1]) / (2.0 * FINE);
        if (std::abs(ex) <= 0.5 && std::abs(ey) <= 0.5)
        {
            return true;
        }
    }
    return false;
}

// The warehouse from above, one character FINE wide and 2 FINE high: # where the robot's centre
// cannot be, the level of the free element there, from 0 for a 1 m element to 3 for a 12.5 cm
// one, * the path, S and G the start and the goal
void draw(const BoxWorld &world, const AdaptiveOccupancyMap &map, const std::vector<Point> &path)
{
    const auto &mesh = map.mesh();
    const int cols = static_cast<int>(std::lround(world.width() / FINE));
    const int rows = static_cast<int>(std::lround(world.height() / (2.0 * FINE)));
    for (int r = rows - 1; r >= 0; --r)
    {
        std::cout << "  ";
        for (int c = 0; c < cols; ++c)
        {
            const Point p{(c + 0.5) * FINE, (r + 0.5) * 2.0 * FINE};
            const uint_t e = map.find_element(p);
            char ch = map.is_free(e) ? static_cast<char>('0' + mesh.element(e).level) : '#';
            if (map.is_free(e) && near_path(path, p))
            {
                ch = '*';
            }
            const auto at = [&](const Point &q) {
                return static_cast<int>(q[0] / FINE) == c &&
                       static_cast<int>(q[1] / (2.0 * FINE)) == r;
            };
            if (at(world.start()))
            {
                ch = 'S';
            }
            if (at(world.goal()))
            {
                ch = 'G';
            }
            std::cout << ch;
        }
        std::cout << "\n";
    }
}

void report(const std::string &map, const std::string &search, bool found, real_t length,
            uint_t n_expanded)
{
    std::cout << "  " << std::left << std::setw(10) << map << std::setw(22) << search << std::right;
    if (!found)
    {
        std::cout << "no path\n";
        return;
    }
    std::cout << std::fixed << std::setprecision(2) << std::setw(7) << length << " m"
              << std::setw(10) << n_expanded << "\n";
}

void run()
{
    const BoxWorld world = BoxWorld::warehouse();
    const Point start = world.start();
    const Point goal = world.goal();
    const OccupancyGrid grid = world.occupancy_grid(FINE);
    const AdaptiveOccupancyMap map = world.adaptive_map(ROOT, FINE);
    const auto &mesh = map.mesh();

    bitsim::utils::io::print_title("1. Two maps of the warehouse");
    std::cout << "  uniform grid   " << grid.n_cols() * grid.n_rows() << " cells of " << FINE
              << " m, " << grid.n_occupied() << " occupied\n";
    std::cout << "  adaptive mesh  " << mesh.n_elements() << " elements from " << ROOT
              << " m down to " << FINE << " m, " << map.n_occupied() << " occupied\n";
    std::vector<uint_t> per_level(mesh.max_level() + 1, 0);
    for (uint_t e = 0; e < mesh.n_elements(); ++e)
    {
        ++per_level[mesh.element(e).level];
    }
    for (uint_t level = 0; level < per_level.size(); ++level)
    {
        std::cout << "    level " << level << "  " << std::setw(6) << std::fixed
                  << std::setprecision(4) << std::ldexp(ROOT, -static_cast<int>(level)) << " m  "
                  << std::setw(4) << per_level[level] << " elements\n";
    }
    std::cout << "  " << mesh.hanging_nodes().size()
              << " hanging nodes, where a side meets two finer elements\n\n";
    const MeshPath a_star = a_star_mesh(map, start, goal);
    draw(world, map, a_star.points);

    bitsim::utils::io::print_title("2. How the searches compare");
    std::cout << "  map       search                 length  expanded\n";
    const GridCell s = grid.to_cell(start[0], start[1]);
    const GridCell g = grid.to_cell(goal[0], goal[1]);
    const auto grid_a_star = a_star_grid(grid, s, g);
    const auto grid_theta = theta_star_grid(grid, s, g);
    report("uniform", "A*", grid_a_star.found,
           grid_path_length(grid, start, goal, grid_a_star.path), grid_a_star.n_expanded);
    report("uniform", "Theta* (any angle)", grid_theta.found,
           grid_path_length(grid, start, goal, grid_theta.path), grid_theta.n_expanded);
    const MeshPath bfs = bfs_mesh(map, start, goal);
    const MeshPath theta = theta_star_mesh(map, start, goal);
    report("adaptive", "breadth-first", bfs.found, bfs.length, bfs.n_expanded);
    report("adaptive", "A*", a_star.found, a_star.length, a_star.n_expanded);
    report("adaptive", "Theta* (any angle)", theta.found, theta.length, theta.n_expanded);

    bitsim::utils::io::print_title("3. Theta* on the adaptive mesh");
    draw(world, map, theta.points);
    std::cout << "\n  " << theta.points.size() << " points:";
    for (const Point &p : theta.points)
    {
        std::cout << std::fixed << std::setprecision(3) << " (" << p[0] << ", " << p[1] << ")";
    }
    std::cout << "\n";

    bitsim::utils::io::print_title("4. A robot that is too wide for the door");
    const AdaptiveOccupancyMap wide = world.adaptive_map(ROOT, FINE, 0.45);
    const MeshPath none = a_star_mesh(wide, start, goal);
    report("adaptive", "A*, radius 0.45 m", none.found, none.length, none.n_expanded);
}

} // namespace adaptive_mesh_planning

int main()
{
    adaptive_mesh_planning::run();
    return 0;
}
