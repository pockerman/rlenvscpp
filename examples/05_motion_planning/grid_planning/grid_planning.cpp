// Planning a path for a robot across a warehouse on a grid. The floor is cut into cells of 10 cm,
// the shelves and walls are grown by the robot's radius so that the robot can be planned as a
// point, and the free cells are searched. The example runs several grid planners on the same
// warehouse and compares them: breadth-first search, Dijkstra, A* (plain, weighted, and axes
// only), and Theta*, which plans at any angle rather than along the grid.
//
// The warehouse is bitsim::worlds::BoxWorld::warehouse(), shared with the rrt example.
//
// Usage: grid_planning

#include "bitsim/bitsim_types.h"
#include "bitsim/planning/grid_search.h"
#include "bitsim/planning/occupancy_grid.h"
#include "bitsim/utils/io/print_utils.h"
#include "bitsim/worlds/box_world.h"

#include <iomanip>
#include <iostream>
#include <set>
#include <string>
#include <vector>

namespace grid_planning
{

using bitsim::int_t;
using bitsim::real_t;
using namespace bitsim::planning;
using bitsim::worlds::BoxWorld;

const real_t CELL = 0.1; // [m]

// The cells a path passes through, with the straight segments of an any-angle path filled in so
// that the corner cells of a Theta* path are joined up
std::vector<GridCell> densify(const std::vector<GridCell> &path)
{
    std::vector<GridCell> cells;
    for (std::size_t i = 0; i < path.size(); ++i)
    {
        if (i == 0)
        {
            cells.push_back(path[i]);
            continue;
        }
        // step from path[i - 1] to path[i] one cell at a time
        GridCell c = path[i - 1];
        const int_t dx = std::abs(path[i].col - c.col);
        const int_t dy = std::abs(path[i].row - c.row);
        const int_t x_inc = path[i].col > c.col ? 1 : -1;
        const int_t y_inc = path[i].row > c.row ? 1 : -1;
        int_t error = dx - dy;
        while (c != path[i])
        {
            if (error > 0)
            {
                c.col += x_inc;
                error -= 2 * dy;
            }
            else if (error < 0)
            {
                c.row += y_inc;
                error += 2 * dx;
            }
            else
            {
                c.col += x_inc;
                c.row += y_inc;
                error += 2 * dx - 2 * dy;
            }
            cells.push_back(c);
        }
    }
    return cells;
}

// The warehouse from above, two cells a character: # an obstacle, : where the robot's centre
// cannot go, * the path, S and G the start and the goal
void draw(const BoxWorld &world, const OccupancyGrid &obstacles, const OccupancyGrid &grown,
          const std::vector<GridCell> &path)
{
    std::set<std::pair<int, int>> on_path;
    for (const auto &c : densify(path))
    {
        on_path.insert({static_cast<int>(c.col / 2), static_cast<int>(c.row / 2)});
    }
    const GridCell s = grown.to_cell(world.start()[0], world.start()[1]);
    const GridCell g = grown.to_cell(world.goal()[0], world.goal()[1]);
    const int cols = static_cast<int>(grown.n_cols() / 2);
    const int rows = static_cast<int>(grown.n_rows() / 2);
    for (int r = rows - 1; r >= 0; --r)
    {
        std::cout << "  ";
        for (int c = 0; c < cols; ++c)
        {
            const GridCell cell{2 * c, 2 * r};
            char ch = ' ';
            if (!obstacles.is_free(cell))
            {
                ch = '#';
            }
            else if (!grown.is_free(cell))
            {
                ch = ':';
            }
            if (on_path.count({c, r}))
            {
                ch = '*';
            }
            if (c == s.col / 2 && r == s.row / 2)
            {
                ch = 'S';
            }
            if (c == g.col / 2 && r == g.row / 2)
            {
                ch = 'G';
            }
            std::cout << ch;
        }
        std::cout << "\n";
    }
}

void report(const std::string &name, const SearchResult<GridCell> &result)
{
    std::cout << "  " << std::left << std::setw(26) << name << std::right;
    if (!result.found)
    {
        std::cout << "no path\n";
        return;
    }
    std::cout << std::fixed << std::setprecision(2) << std::setw(8) << result.cost << " m"
              << std::setw(10) << result.n_expanded << " cells expanded\n";
}

void run()
{
    const BoxWorld world = BoxWorld::warehouse();
    const OccupancyGrid obstacles = world.occupancy_grid(CELL, 0.0);
    const OccupancyGrid grid = world.occupancy_grid(CELL); // grown by the robot's radius
    const GridCell start = grid.to_cell(world.start()[0], world.start()[1]);
    const GridCell goal = grid.to_cell(world.goal()[0], world.goal()[1]);

    bitsim::utils::io::print_title("1. The warehouse and the shortest path");
    std::cout << "  " << grid.n_cols() << " x " << grid.n_rows() << " cells of " << CELL << " m, "
              << grid.n_occupied() << " of them too close to an obstacle\n\n";
    const auto best = a_star_grid(grid, start, goal);
    draw(world, obstacles, grid, best.path);

    bitsim::utils::io::print_title("2. How the searches compare");
    std::cout << "  search                        length   expanded\n";
    report("breadth-first", bfs_grid(grid, start, goal));
    report("Dijkstra (weight 0)", a_star_grid(grid, start, goal, true, 0.0));
    report("A*", best);
    report("weighted A* (weight 3)", a_star_grid(grid, start, goal, true, 3.0));
    report("A*, moves along the axes", a_star_grid(grid, start, goal, false));
    report("Theta* (any angle)", theta_star_grid(grid, start, goal));

    bitsim::utils::io::print_title("3. Theta*: a path at any angle");
    const auto any_angle = theta_star_grid(grid, start, goal);
    draw(world, obstacles, grid, any_angle.path);
    std::cout << std::fixed << std::setprecision(2) << "\n  A* along the grid  " << best.cost
              << " m, " << best.path.size() << " cells\n  Theta* any angle   " << any_angle.cost
              << " m, " << any_angle.path.size() << " corners\n";

    bitsim::utils::io::print_title("4. A robot that is too wide for the door");
    const OccupancyGrid wide = world.occupancy_grid(CELL, 0.45);
    report("A*, robot radius 0.45 m", a_star_grid(wide, start, goal));
}

} // namespace grid_planning

int main()
{
    grid_planning::run();
    return 0;
}
