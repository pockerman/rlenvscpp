// Building a map before planning a path. A robot does not start with the warehouse; it has to
// measure it. This example drives a robot to a set of vantage points, takes a 360 degree range
// scan at each by ray-casting the true BoxWorld::warehouse() geometry with a little noise, and
// folds the beams into a probabilistic occupancy grid (log-odds). It then thresholds and grows
// the built map into an OccupancyGrid and plans A* across it, exactly as the grid_planning
// example does on the known map.
//
// Usage: occupancy_mapping

#include "bitsim/bitsim_types.h"
#include "bitsim/planning/grid_search.h"
#include "bitsim/planning/occupancy_grid.h"
#include "bitsim/planning/probability_grid.h"
#include "bitsim/utils/io/print_utils.h"
#include "bitsim/worlds/box_world.h"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <random>
#include <set>
#include <string>
#include <vector>

namespace occupancy_mapping
{

using bitsim::int_t;
using bitsim::real_t;
using bitsim::uint_t;
using namespace bitsim::planning;
using bitsim::worlds::BoxWorld;

const real_t CELL = 0.1;   // [m]
const real_t MARGIN = 0.5; // [m] the map reaches this far past the walls, to capture them
// The map's cells start half a cell off the warehouse's 10 cm layout, so the faces of the
// shelves fall mid-cell. Aligned, every face would sit on a cell boundary and the range noise
// would split its hits between two cells, fattening each obstacle by a cell. Try 0.0
const real_t MAP_OFFSET = CELL / 2.0;
const real_t ORIGIN = -MARGIN + MAP_OFFSET; // [m] the lower left corner of the map
const real_t MAX_RANGE = 6.0;               // [m] the sensor's reach
const uint_t N_BEAMS = 180;                 // beams in one 360 degree scan
const real_t NOISE_STD = 0.02;              // [m] range noise
const real_t SCAN_STEP = 0.5;               // [m] the grid of vantage points
const real_t SCAN_CLEAR = 0.3;              // [m] keep the sensor this clear of obstacles

// The poses the robot scans from: a grid of points in the free space
std::vector<std::array<real_t, 3>> scan_poses(const BoxWorld &world)
{
    std::vector<std::array<real_t, 3>> poses;
    for (real_t y = SCAN_STEP; y < world.height(); y += SCAN_STEP)
    {
        for (real_t x = SCAN_STEP; x < world.width(); x += SCAN_STEP)
        {
            if (world.is_free({x, y}, SCAN_CLEAR))
            {
                poses.push_back({x, y, 0.0});
            }
        }
    }
    return poses;
}

// Build the map: at every pose, cast N_BEAMS rays against the true geometry, add noise, and fold
// the scan into the probabilistic grid
void map_the_warehouse(const BoxWorld &world, ProbabilityGrid &grid)
{
    std::mt19937 rng(1);
    std::normal_distribution<real_t> noise(0.0, NOISE_STD);

    std::vector<real_t> bearings(N_BEAMS);
    for (uint_t i = 0; i < N_BEAMS; ++i)
    {
        bearings[i] = 2.0 * M_PI * i / N_BEAMS;
    }

    for (const auto &pose : scan_poses(world))
    {
        std::vector<real_t> ranges(N_BEAMS);
        for (uint_t i = 0; i < N_BEAMS; ++i)
        {
            const auto beam = world.ray_cast({pose[0], pose[1]}, pose[2] + bearings[i], MAX_RANGE);
            ranges[i] = beam.hit ? std::max(0.0, beam.distance + noise(rng)) : MAX_RANGE;
        }
        grid.integrate_scan(pose, bearings, ranges, MAX_RANGE);
    }
}

// The built map from above, two cells a character, each showing the most occupied of its four
// cells: '#' likely occupied, '.' likely free, ':' seen but unsure, ' ' never seen, S and G the
// start and the goal
void draw_map(const ProbabilityGrid &grid, const GridCell &start, const GridCell &goal)
{
    const int cols = static_cast<int>(grid.n_cols() / 2);
    const int rows = static_cast<int>(grid.n_rows() / 2);
    for (int r = rows - 1; r >= 0; --r)
    {
        std::cout << "  ";
        for (int c = 0; c < cols; ++c)
        {
            bool known = false;
            real_t p_max = 0.0;
            for (int k = 0; k < 4; ++k)
            {
                const GridCell cell{2 * c + k % 2, 2 * r + k / 2};
                if (grid.is_known(cell))
                {
                    known = true;
                    p_max = std::max(p_max, grid.probability(cell));
                }
            }
            char ch = ' ';
            if (known)
            {
                ch = p_max >= 0.65 ? '#' : (p_max <= 0.35 ? '.' : ':');
            }
            if (c == start.col / 2 && r == start.row / 2)
            {
                ch = 'S';
            }
            if (c == goal.col / 2 && r == goal.row / 2)
            {
                ch = 'G';
            }
            std::cout << ch;
        }
        std::cout << "\n";
    }
}

// A map and its path, two cells a character: '#' an obstacle, ':' grown or never seen, '*' the
// path, S and G
void draw_path(const OccupancyGrid &obstacles, const OccupancyGrid &planning,
               const std::vector<GridCell> &path, const GridCell &start, const GridCell &goal)
{
    std::set<std::pair<int, int>> on_path;
    for (const auto &c : path)
    {
        on_path.insert({static_cast<int>(c.col / 2), static_cast<int>(c.row / 2)});
    }
    const int cols = static_cast<int>(planning.n_cols() / 2);
    const int rows = static_cast<int>(planning.n_rows() / 2);
    for (int r = rows - 1; r >= 0; --r)
    {
        std::cout << "  ";
        for (int c = 0; c < cols; ++c)
        {
            bool obstacle = false;
            bool blocked = false;
            for (int k = 0; k < 4; ++k)
            {
                const GridCell cell{2 * c + k % 2, 2 * r + k / 2};
                obstacle = obstacle || !obstacles.is_free(cell);
                blocked = blocked || !planning.is_free(cell);
            }
            char ch = obstacle ? '#' : (blocked ? ':' : ' ');
            if (on_path.count({c, r}))
            {
                ch = '*';
            }
            if (c == start.col / 2 && r == start.row / 2)
            {
                ch = 'S';
            }
            if (c == goal.col / 2 && r == goal.row / 2)
            {
                ch = 'G';
            }
            std::cout << ch;
        }
        std::cout << "\n";
    }
}

// The grid a robot of the given radius is planned on as a point: the cells of blocked, with
// every cell of obstacles grown by a disc of that radius, the exact clearance of a round robot
OccupancyGrid inflate(OccupancyGrid blocked, const OccupancyGrid &obstacles, real_t radius)
{
    for (uint_t row = 0; row < obstacles.n_rows(); ++row)
    {
        for (uint_t col = 0; col < obstacles.n_cols(); ++col)
        {
            const GridCell c{static_cast<int_t>(col), static_cast<int_t>(row)};
            if (!obstacles.is_free(c))
            {
                const auto p = obstacles.to_world(c);
                blocked.add_circle(p[0], p[1], radius);
            }
        }
    }
    return blocked;
}

// The true warehouse on the same cells as the built map: the boxes, and everything outside the
// walls, which the robot can no more enter than a shelf. A cell whose centre lies on a face is
// counted in, as the built map counts the cell a beam ends on
OccupancyGrid true_obstacles(const BoxWorld &world, uint_t n_cols, uint_t n_rows)
{
    const real_t eps = 1.0e-6;
    const real_t far = 1.0e3;
    OccupancyGrid grid(n_cols, n_rows, CELL, ORIGIN, ORIGIN);
    for (const auto &b : world.obstacles())
    {
        grid.add_rectangle(b.x0 - eps, b.y0 - eps, b.x1 + eps, b.y1 + eps);
    }
    const real_t w = world.width();
    const real_t h = world.height();
    grid.add_rectangle(-far, -far, eps, far);    // left of the warehouse
    grid.add_rectangle(w - eps, -far, far, far); // right
    grid.add_rectangle(-far, -far, far, eps);    // below
    grid.add_rectangle(-far, h - eps, far, far); // above
    return grid;
}

void run()
{
    const BoxWorld world = BoxWorld::warehouse();
    // the map covers the warehouse and a margin around it, so the outer walls land inside it
    const uint_t n_cols = static_cast<uint_t>(std::lround((world.width() + 2 * MARGIN) / CELL));
    const uint_t n_rows = static_cast<uint_t>(std::lround((world.height() + 2 * MARGIN) / CELL));

    ProbabilityGrid grid(n_cols, n_rows, CELL, ORIGIN, ORIGIN);
    map_the_warehouse(world, grid);

    const GridCell start = grid.to_cell(world.start()[0], world.start()[1]);
    const GridCell goal = grid.to_cell(world.goal()[0], world.goal()[1]);

    bitsim::utils::io::print_title("1. The map built from the scans");
    std::cout << "  " << scan_poses(world).size() << " scans of " << N_BEAMS << " beams, reach "
              << MAX_RANGE << " m\n\n";
    draw_map(grid, start, goal);

    bitsim::utils::io::print_title("2. Planning on the built map");
    // the sensed obstacles, grown by the robot's radius; unknown cells stay blocked, ungrown
    const OccupancyGrid sensed = grid.to_occupancy_grid(0.5, false);
    const OccupancyGrid built =
        inflate(grid.to_occupancy_grid(0.5, true), sensed, world.robot_radius());
    const auto built_path = a_star_grid(built, start, goal);
    draw_path(sensed, built, built_path.path, start, goal);

    bitsim::utils::io::print_title("3. The built map against the true map");
    // the true warehouse on the same cells, grown the same way, so only the mapping differs
    const OccupancyGrid truth_obstacles = true_obstacles(world, n_cols, n_rows);
    const OccupancyGrid truth = inflate(truth_obstacles, truth_obstacles, world.robot_radius());
    const auto true_path = a_star_grid(truth, start, goal);

    uint_t disagree = 0;
    for (uint_t row = 0; row < n_rows; ++row)
    {
        for (uint_t col = 0; col < n_cols; ++col)
        {
            const GridCell c{static_cast<int_t>(col), static_cast<int_t>(row)};
            if (built.is_free(c) != truth.is_free(c))
            {
                ++disagree;
            }
        }
    }
    std::cout << std::fixed << std::setprecision(2);
    std::cout << "  A* on the built map  " << built_path.cost << " m, " << built_path.n_expanded
              << " cells expanded\n";
    std::cout << "  A* on the true map   " << true_path.cost << " m, " << true_path.n_expanded
              << " cells expanded\n";
    std::cout << "  the two planning grids disagree on " << disagree << " of " << n_cols * n_rows
              << " cells\n";
}

} // namespace occupancy_mapping

int main()
{
    occupancy_mapping::run();
    return 0;
}
