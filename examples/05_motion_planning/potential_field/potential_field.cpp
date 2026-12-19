// Planning with an artificial potential field. The goal pulls the robot and the obstacles push it,
// and the robot rolls downhill along the sum. In an open room that is all it takes. Where the pull
// and the pushes cancel the robot stops in a local minimum short of the goal: the example builds
// a cup that traps it, walks it out at random, and then crosses the warehouse of the
// grid_planning and rrt examples the same way.
//
// The field is bitsim::planning::PotentialField over a bitsim::worlds::BoxWorld.
//
// Usage: potential_field

#include "bitsim/planning/potential_field.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/planning/grid_search.h"
#include "bitsim/planning/occupancy_grid.h"
#include "bitsim/planning/rrt.h"
#include "bitsim/utils/io/print_utils.h"
#include "bitsim/worlds/box_world.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

namespace potential_field
{

using bitsim::real_t;
using bitsim::uint_t;
using namespace bitsim::planning;
using bitsim::worlds::BoxWorld;
using Point = PotentialField::Point;

// An 8 x 5 m room with three boxes, none of them square across the way to the goal
const BoxWorld ROOM(8.0, 5.0,
                    {
                        {2.0, 2.2, 3.0, 3.2},
                        {4.2, 0.6, 5.0, 1.8},
                        {5.0, 3.2, 5.8, 4.4},
                    },
                    0.25, {0.7, 0.7}, {7.2, 3.2});

// A cup open towards the start, with the goal straight behind it
const BoxWorld CUP(8.0, 5.0,
                   {
                       {4.0, 1.0, 4.3, 4.0}, // the bottom of the cup
                       {3.0, 1.0, 4.0, 1.3}, // its lower side
                       {3.0, 3.7, 4.0, 4.0}, // its upper side
                   },
                   0.25, {0.7, 2.5}, {7.3, 2.5});

// The warehouse of the grid_planning and rrt examples
const BoxWorld WAREHOUSE = BoxWorld::warehouse();

// How far the escape walks of sections 4 and 5 may go before plan() gives up
const uint_t MAX_STEPS = 100000;

std::string status(PotentialField::Status s)
{
    switch (s)
    {
    case PotentialField::Status::REACHED:
        return "reached";
    case PotentialField::Status::LOCAL_MINIMUM:
        return "local minimum";
    default:
        return "out of steps";
    }
}

real_t distance(const Point &a, const Point &b) { return std::hypot(a[0] - b[0], a[1] - b[1]); }

// The closest the robot's edge came to an obstacle or a wall along a path [m]
real_t closest(const PotentialField &field, const std::vector<Point> &path)
{
    real_t c = field.clearance(path.front());
    for (const auto &p : path)
    {
        c = std::min(c, field.clearance(p));
    }
    return c;
}

// The length of the A* path on the world cut into 10 cm cells, to compare with [m]
real_t a_star_length(const BoxWorld &world)
{
    const OccupancyGrid grid = world.occupancy_grid(0.1);
    const auto &s = world.start();
    const auto &g = world.goal();
    return a_star_grid(grid, grid.to_cell(s[0], s[1]), grid.to_cell(g[0], g[1])).cost;
}

// The way a path with random walks found: its loops cut out, then shortened along straight free
// segments the way RRT::shortcut shortens a tree's path
std::vector<Point> the_way(const BoxWorld &world, const std::vector<Point> &path)
{
    const RRT straight({0.0, 0.0}, {world.width(), world.height()},
                       [&world](const Point &p) { return world.is_free(p); }, {});
    return straight.shortcut(PotentialField::remove_loops(path, 0.05));
}

// The world, 0.2 m a character: # an obstacle, . where the robot went, * the way it found,
// x a local minimum, S the start, G the goal
void draw(const BoxWorld &world, const std::vector<Point> &visited, const std::vector<Point> &way,
          const std::vector<Point> &minima)
{
    const int cols = static_cast<int>(world.width() / 0.2);
    const int rows = static_cast<int>(world.height() / 0.2);
    std::vector<std::string> canvas(rows, std::string(cols, ' '));
    const auto put = [&](const Point &p, char ch)
    {
        const int c = std::clamp(static_cast<int>(p[0] / 0.2), 0, cols - 1);
        const int r = std::clamp(static_cast<int>(p[1] / 0.2), 0, rows - 1);
        canvas[r][c] = ch;
    };
    for (int r = 0; r < rows; ++r)
    {
        for (int c = 0; c < cols; ++c)
        {
            const Point centre{(c + 0.5) * 0.2, (r + 0.5) * 0.2};
            for (const auto &b : world.obstacles())
            {
                if (centre[0] >= b.x0 && centre[0] <= b.x1 && centre[1] >= b.y0 &&
                    centre[1] <= b.y1)
                {
                    canvas[r][c] = '#';
                }
            }
        }
    }
    for (const auto &p : visited)
    {
        put(p, '.');
    }
    // the way, every 5 cm along each segment
    for (std::size_t i = 1; i < way.size(); ++i)
    {
        const int n = std::max(1, static_cast<int>(distance(way[i - 1], way[i]) / 0.05));
        for (int k = 0; k <= n; ++k)
        {
            const real_t t = static_cast<real_t>(k) / n;
            put({way[i - 1][0] + t * (way[i][0] - way[i - 1][0]),
                 way[i - 1][1] + t * (way[i][1] - way[i - 1][1])},
                '*');
        }
    }
    for (const auto &m : minima)
    {
        put(m, 'x');
    }
    put(world.start(), 'S');
    put(world.goal(), 'G');
    for (int r = rows - 1; r >= 0; --r)
    {
        std::cout << "  |" << canvas[r] << "|\n";
    }
}

// Plain descent, then descent with random walks out of the minima, for five seeds
void escape(const BoxWorld &world, real_t rho_0)
{
    PotentialField::Parameters parameters;
    parameters.rho_0 = rho_0;
    PotentialField plain(world, parameters);
    const auto stuck = plain.plan();
    std::cout << "  plain descent: " << status(stuck.status) << " at (" << stuck.path.back()[0]
              << ", " << stuck.path.back()[1] << "), " << distance(stuck.path.back(), world.goal())
              << " m from the goal\n\n";

    std::cout << "  seed  escapes   steps   walked [m]   the way [m]\n";
    parameters.max_escapes = 50;
    parameters.max_steps = MAX_STEPS;
    PotentialField::Result shown{};
    uint_t shown_seed = 0;
    for (uint_t seed = 1; seed <= 5; ++seed)
    {
        parameters.seed = seed;
        PotentialField field(world, parameters);
        const auto r = field.plan();
        std::cout << std::setw(6) << seed << std::setw(9) << r.n_escapes << std::setw(8)
                  << r.n_steps << std::setw(13) << PotentialField::length(r.path);
        if (r.status == PotentialField::Status::REACHED)
        {
            std::cout << std::setw(14) << PotentialField::length(the_way(world, r.path)) << "\n";
        }
        else
        {
            std::cout << "   " << status(r.status) << "\n";
        }
        // draw the seed that got there quickest
        if (r.status == PotentialField::Status::REACHED &&
            (shown_seed == 0 || r.n_steps < shown.n_steps))
        {
            shown = r;
            shown_seed = seed;
        }
    }
    std::cout << "  A* on a 10 cm grid: " << a_star_length(world) << " m\n";
    if (shown_seed != 0)
    {
        std::cout << "\nSeed " << shown_seed << ":\n\n";
        draw(world, shown.path, the_way(world, shown.path), shown.minima);
    }
}

void run()
{
    std::cout << std::fixed << std::setprecision(2);

    bitsim::utils::io::print_title("1. Rolling down the field of an open room");
    PotentialField room(ROOM);
    const auto r = room.plan();
    std::cout << "  " << status(r.status) << " in " << r.n_steps << " steps of "
              << room.parameters().step * 100 << " cm\n\n";
    draw(ROOM, {}, r.path, r.minima);
    std::cout << "\n  path               " << PotentialField::length(r.path)
              << " m\n  straight line      " << distance(ROOM.start(), ROOM.goal())
              << " m\n  A* on a 10 cm grid " << a_star_length(ROOM) << " m\n  closest to a box   "
              << closest(room, r.path) << " m\n";

    bitsim::utils::io::print_title("2. How far, and how hard, the obstacles push");
    std::cout << "  rho_0 [m]   eta   status          path [m]   closest [m]\n";
    const auto row = [](real_t rho_0, real_t eta)
    {
        PotentialField::Parameters parameters;
        parameters.rho_0 = rho_0;
        parameters.eta = eta;
        PotentialField field(ROOM, parameters);
        const auto result = field.plan();
        std::cout << std::setw(11) << rho_0 << std::setw(6) << eta << "   " << std::left
                  << std::setw(15) << status(result.status) << std::right << std::setw(9)
                  << PotentialField::length(PotentialField::remove_loops(result.path, 0.05))
                  << std::setw(14) << closest(field, result.path) << "\n";
    };
    for (const real_t rho_0 : {0.1, 0.25, 0.5, 1.0})
    {
        row(rho_0, 0.05);
    }
    for (const real_t eta : {0.01, 0.2})
    {
        row(1.0, eta);
    }

    bitsim::utils::io::print_title("3. A cup: a local minimum");
    PotentialField::Parameters cup_parameters;
    cup_parameters.rho_0 = 0.25;
    PotentialField cup(CUP, cup_parameters);
    const auto trapped = cup.plan();
    const Point last = trapped.path.back();
    std::cout << "  " << status(trapped.status) << " at (" << last[0] << ", " << last[1]
              << ") after " << trapped.n_steps << " steps, " << distance(last, CUP.goal())
              << " m from the goal\n\n";
    draw(CUP, {}, trapped.path, trapped.minima);

    // The robot steps back and forth over the point where the forces cancel; find it by halving
    // the stretch of the line y = 2.5 between where the force pushes forwards and backwards
    real_t forwards = CUP.start()[0];
    real_t backwards = last[0] + cup.parameters().step;
    for (int k = 0; k < 40; ++k)
    {
        const real_t x = 0.5 * (forwards + backwards);
        (cup.force({x, 2.5})[0] > 0.0 ? forwards : backwards) = x;
    }
    const Point m{0.5 * (forwards + backwards), 2.5};
    const auto pull = cup.attractive_force(m);
    const auto push = cup.repulsive_force(m);
    auto total = cup.force(m);
    for (auto &t : total)
    {
        t = std::abs(t) < 5.0e-4 ? 0.0 : t; // no -0.000 for what rounds to zero
    }
    std::cout << std::setprecision(3) << "\n  the forces cancel at (" << m[0] << ", " << m[1]
              << "), " << cup.clearance(m) << " m from the cup\n"
              << "                      x        y\n"
              << "  the goal's pull " << std::setw(8) << pull[0] << " " << std::setw(8) << pull[1]
              << "\n  the cup's push  " << std::setw(8) << push[0] << " " << std::setw(8) << push[1]
              << "\n  the sum         " << std::setw(8) << total[0] << " " << std::setw(8)
              << total[1] << "\n"
              << std::setprecision(2);

    bitsim::utils::io::print_title("4. Walking out of the cup at random");
    escape(CUP, 0.25);

    bitsim::utils::io::print_title("5. Across the warehouse");
    escape(WAREHOUSE, 0.1);
}

} // namespace potential_field

int main()
{
    potential_field::run();
    return 0;
}
