// Planning a path across the warehouse of the grid_planning example with a rapidly exploring
// random tree. The tree does not cut the floor into cells: it grows branches into random points
// of the free space until one reaches the goal. The example draws the tree and its path, shortens
// the path, and compares runs with different seeds and branch lengths with the path of A*.
//
// The warehouse is bitsim::worlds::BoxWorld::warehouse(), shared with the grid_planning example.
//
// Usage: rrt

#include "bitsim/planning/rrt.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/planning/grid_search.h"
#include "bitsim/planning/occupancy_grid.h"
#include "bitsim/utils/io/print_utils.h"
#include "bitsim/worlds/box_world.h"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

namespace rrt
{

using bitsim::real_t;
using bitsim::uint_t;
using namespace bitsim::planning;
using bitsim::worlds::BoxWorld;

const real_t CELL = 0.1;

// The warehouse of the grid_planning example; the tree needs only its point test, is_free()
const BoxWorld WORLD = BoxWorld::warehouse();
const RRT::Point START = WORLD.start();
const RRT::Point GOAL = WORLD.goal();

bool is_free(const RRT::Point &p) { return WORLD.is_free(p); }

// The warehouse, 0.2 m a character: # an obstacle, . a node of the tree, * the path
void draw(const RRT &tree, const std::vector<RRT::Point> &path)
{
    const int cols = static_cast<int>(WORLD.width() / 0.2);
    const int rows = static_cast<int>(WORLD.height() / 0.2);
    std::vector<std::string> canvas(rows, std::string(cols, ' '));
    const auto put = [&](const RRT::Point &p, char ch)
    {
        const int c = std::min(cols - 1, static_cast<int>(p[0] / 0.2));
        const int r = std::min(rows - 1, static_cast<int>(p[1] / 0.2));
        canvas[r][c] = ch;
    };
    for (int r = 0; r < rows; ++r)
    {
        for (int c = 0; c < cols; ++c)
        {
            const RRT::Point centre{(c + 0.5) * 0.2, (r + 0.5) * 0.2};
            for (const auto &b : WORLD.obstacles())
            {
                if (centre[0] >= b.x0 && centre[0] <= b.x1 && centre[1] >= b.y0 &&
                    centre[1] <= b.y1)
                {
                    canvas[r][c] = '#';
                }
            }
        }
    }
    for (const auto &node : tree.tree())
    {
        put(node.p, '.');
    }
    // The path, every 5 cm along each segment
    for (std::size_t i = 1; i < path.size(); ++i)
    {
        const real_t d = std::hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1]);
        const int n = std::max(1, static_cast<int>(d / 0.05));
        for (int k = 0; k <= n; ++k)
        {
            const real_t t = static_cast<real_t>(k) / n;
            put({path[i - 1][0] + t * (path[i][0] - path[i - 1][0]),
                 path[i - 1][1] + t * (path[i][1] - path[i - 1][1])},
                '*');
        }
    }
    put(START, 'S');
    put(GOAL, 'G');
    for (int r = rows - 1; r >= 0; --r)
    {
        std::cout << "  |" << canvas[r] << "|\n";
    }
}

void run()
{
    // A* on the same warehouse, cut into cells and grown by the robot's radius, to compare with
    const OccupancyGrid grid = WORLD.occupancy_grid(CELL);
    const auto a_star =
        a_star_grid(grid, grid.to_cell(START[0], START[1]), grid.to_cell(GOAL[0], GOAL[1]));

    bitsim::utils::io::print_title("1. A tree, its path, and the path shortened");
    RRT tree({0.0, 0.0}, {WORLD.width(), WORLD.height()}, is_free, {});
    if (!tree.plan(START, GOAL))
    {
        std::cout << "  the tree did not reach the goal\n";
        return;
    }
    const auto path = tree.path();
    const auto shorter = tree.shortcut(path);
    std::cout << "  " << tree.n_iterations() << " iterations, " << tree.tree().size()
              << " nodes; the path has " << path.size() << " points, shortened " << shorter.size()
              << "\n\n";
    draw(tree, shorter);
    std::cout << std::fixed << std::setprecision(2) << "\n  path of the tree  " << RRT::length(path)
              << " m\n  shortened         " << RRT::length(shorter) << " m\n  A* on the grid    "
              << a_star.cost << " m\n";

    bitsim::utils::io::print_title("2. Every seed finds another path");
    std::cout << "  seed  iterations   nodes   path [m]   shortened [m]\n";
    for (uint_t seed = 1; seed <= 5; ++seed)
    {
        RRT run({0.0, 0.0}, {WORLD.width(), WORLD.height()}, is_free, {}, seed);
        if (!run.plan(START, GOAL))
        {
            std::cout << std::setw(6) << seed << "  no path\n";
            continue;
        }
        std::cout << std::setw(6) << seed << std::setw(12) << run.n_iterations() << std::setw(8)
                  << run.tree().size() << std::setw(11) << RRT::length(run.path()) << std::setw(16)
                  << RRT::length(run.shortcut(run.path())) << "\n";
    }

    bitsim::utils::io::print_title("3. The length of the branches");
    std::cout << "  step [m]  iterations   nodes   path [m]\n";
    for (const real_t step : {0.05, 0.2, 0.5, 1.0})
    {
        RRT::Parameters parameters;
        parameters.step = step;
        RRT run({0.0, 0.0}, {WORLD.width(), WORLD.height()}, is_free, parameters);
        const bool found = run.plan(START, GOAL);
        std::cout << std::setw(10) << step << std::setw(12) << run.n_iterations() << std::setw(8)
                  << run.tree().size();
        if (found)
        {
            std::cout << std::setw(11) << RRT::length(run.path());
        }
        else
        {
            std::cout << "    no path";
        }
        std::cout << "\n";
    }
}

} // namespace rrt

int main()
{
    rrt::run();
    return 0;
}
