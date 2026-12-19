// Planning with a harmonic potential: a potential that solves Laplace's equation in the free
// space, so it has no local minima, and a robot that rolls down it reaches the goal from wherever
// it starts. The potential is solved for with finite elements on an adaptive mesh of the world.
// The example compares it with the potential field of the potential_field example, which a cup
// traps, on the same three worlds: an open room, the cup and the warehouse.
//
// The potential is bitsim::planning::HarmonicPotential, on a
// bitsim::planning::AdaptiveOccupancyMap.
//
// Usage: harmonic_potential

#include "bitsim/planning/harmonic_potential.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/mesh/quad_mesh.h"
#include "bitsim/planning/adaptive_occupancy_map.h"
#include "bitsim/planning/mesh_search.h"
#include "bitsim/planning/potential_field.h"
#include "bitsim/utils/io/print_utils.h"
#include "bitsim/worlds/box_world.h"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

namespace harmonic_potential
{

using bitsim::real_t;
using bitsim::uint_t;
using bitsim::mesh::Point;
using namespace bitsim::planning;
using bitsim::worlds::BoxWorld;
using Obstacles = HarmonicPotential::Obstacles;

const real_t ROOT = 1.0;   // the side of the root elements of the mesh [m]
const real_t FINE = 0.125; // the finest elements [m]

// The worlds of the potential_field example: an open room, a cup whose mouth faces the start,
// and the warehouse
const BoxWorld ROOM(8.0, 5.0,
                    {
                        {2.0, 2.2, 3.0, 3.2},
                        {4.2, 0.6, 5.0, 1.8},
                        {5.0, 3.2, 5.8, 4.4},
                    },
                    0.25, {0.7, 0.7}, {7.2, 3.2});

const BoxWorld CUP(8.0, 5.0,
                   {
                       {4.0, 1.0, 4.3, 4.0}, // the bottom of the cup
                       {3.0, 1.0, 4.0, 1.3}, // its lower side
                       {3.0, 3.7, 4.0, 4.0}, // its upper side
                   },
                   0.25, {0.7, 2.5}, {7.3, 2.5});

const BoxWorld WAREHOUSE = BoxWorld::warehouse();

std::string status(HarmonicPotential::Status s)
{
    switch (s)
    {
    case HarmonicPotential::Status::REACHED:
        return "reached";
    case HarmonicPotential::Status::STUCK:
        return "stuck";
    case HarmonicPotential::Status::MAX_STEPS:
        return "out of steps";
    default:
        return "start not free";
    }
}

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

// The world from above, a character 20 cm square: # an obstacle, the potential in tenths, 9 for
// 0.9 to 1, where the robot's centre can be, * the path, S and G the start and the goal
void draw(const BoxWorld &world, const AdaptiveOccupancyMap &map,
          const HarmonicPotential &potential, const std::vector<Point> &path)
{
    const int cols = 40;
    const int rows = 25;
    const real_t size = 0.2;
    std::vector<std::string> picture(rows, std::string(cols, ' '));
    for (int r = 0; r < rows; ++r)
    {
        for (int c = 0; c < cols; ++c)
        {
            const Point p{(c + 0.5) * size, (r + 0.5) * size};
            if (!world.is_free(p, 1.0e-9)) // inside a box: no radius at all is free everywhere
            {
                picture[r][c] = '#';
            }
            else if (map.is_free(p))
            {
                const real_t u = potential.value(p);
                picture[r][c] = static_cast<char>('0' + std::min(9, static_cast<int>(u * 10.0)));
            }
        }
    }
    const auto mark = [&](const Point &p, char ch)
    {
        const int c = static_cast<int>(p[0] / size);
        const int r = static_cast<int>(p[1] / size);
        if (c >= 0 && c < cols && r >= 0 && r < rows)
        {
            picture[r][c] = ch;
        }
    };
    // every 5 cm along the path
    for (std::size_t i = 1; i < path.size(); ++i)
    {
        const Point &a = path[i - 1];
        const Point &b = path[i];
        const int n = 1 + static_cast<int>(std::hypot(b[0] - a[0], b[1] - a[1]) / 0.05);
        for (int k = 0; k <= n; ++k)
        {
            const real_t t = static_cast<real_t>(k) / n;
            mark({a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])}, '*');
        }
    }
    mark(world.start(), 'S');
    mark(world.goal(), 'G');
    for (int r = rows - 1; r >= 0; --r)
    {
        std::cout << "  |" << picture[r] << "|\n";
    }
}

void compare(const std::string &name, const BoxWorld &world, real_t rho_0)
{
    const AdaptiveOccupancyMap map = world.adaptive_map(ROOT, FINE);
    PotentialField::Parameters parameters;
    parameters.rho_0 = rho_0;
    PotentialField classic(world, parameters);
    const auto c = classic.plan();
    const auto held = HarmonicPotential(map, world.start(), world.goal(), Obstacles::HELD).plan();
    const auto insulated = HarmonicPotential(map, world.start(), world.goal()).plan();
    const auto a_star = theta_star_mesh(map, world.start(), world.goal());

    const auto row =
        [&](const std::string &planner, const std::string &result, real_t length, uint_t steps)
    {
        std::cout << "  " << std::left << std::setw(11) << name << std::setw(24) << planner
                  << std::setw(15) << result << std::right << std::fixed << std::setprecision(2)
                  << std::setw(7) << length << std::setw(8) << steps << "\n";
    };
    row("potential field", status(c.status), PotentialField::length(c.path), c.n_steps);
    row("harmonic, held", status(held.status), held.length, held.n_steps);
    row("harmonic, insulated", status(insulated.status), insulated.length, insulated.n_steps);
    row("Theta* on the mesh", a_star.found ? "found" : "no path", a_star.length, a_star.n_expanded);
}

void run()
{
    const AdaptiveOccupancyMap warehouse = WAREHOUSE.adaptive_map(ROOT, FINE);

    bitsim::utils::io::print_title("1. The potential of the warehouse");
    const HarmonicPotential potential(warehouse, WAREHOUSE.start(), WAREHOUSE.goal());
    const auto path = potential.plan();
    std::cout << "  insulated obstacles, 1 at the start, 0 at the goal, on a mesh of "
              << warehouse.mesh().n_elements() << " elements\n";
    std::cout << "  " << status(path.status) << " in " << path.n_steps << " steps, " << std::fixed
              << std::setprecision(2) << path.length << " m\n\n";
    draw(WAREHOUSE, warehouse, potential, path.path);

    bitsim::utils::io::print_title("2. The three worlds of the potential_field example");
    std::cout << "  world      planner                 result          path [m]  steps\n";
    compare("room", ROOM, 0.5);
    compare("cup", CUP, 0.25);
    compare("warehouse", WAREHOUSE, 0.1);
    std::cout << "  (for Theta*, the elements it expanded)\n";

    bitsim::utils::io::print_title("3. Out of the cup");
    const AdaptiveOccupancyMap cup = CUP.adaptive_map(ROOT, FINE);
    const HarmonicPotential out(cup, CUP.start(), CUP.goal());
    const auto round = out.plan();
    std::cout << "  " << status(round.status) << " in " << round.n_steps << " steps, "
              << round.length << " m\n\n";
    draw(CUP, cup, out, round.path);

    bitsim::utils::io::print_title("4. From anywhere in the warehouse");
    uint_t starts = 0;
    uint_t reached = 0;
    real_t longest = 0.0;
    for (real_t x = 0.5; x < 8.0; x += 0.5)
    {
        for (real_t y = 0.5; y < 5.0; y += 0.5)
        {
            if (!warehouse.is_free(Point{x, y}))
            {
                continue;
            }
            ++starts;
            const auto result = HarmonicPotential(warehouse, {x, y}, WAREHOUSE.goal()).plan();
            if (result.status == HarmonicPotential::Status::REACHED)
            {
                ++reached;
                longest = std::max(longest, result.length);
            }
        }
    }
    std::cout << "  from the " << starts << " free points of a 50 cm lattice, " << reached
              << " reach the goal; the longest path is " << longest << " m\n";

    bitsim::utils::io::print_title("5. Why the obstacles are insulated");
    const HarmonicPotential held(warehouse, WAREHOUSE.start(), WAREHOUSE.goal(), Obstacles::HELD);
    std::cout << std::scientific << std::setprecision(1)
              << "  held at 1, the potential at the start differs from 1 by "
              << std::abs(1.0 - held.value(WAREHOUSE.start()))
              << ",\n  the rounding of a double, and has no gradient: "
              << status(held.plan().status) << "\n  insulated, it falls steadily: " << std::fixed
              << std::setprecision(3) << potential.value({2.6, 3.4}) << " before the door, "
              << potential.value({4.6, 3.4}) << " after it\n";
}

} // namespace harmonic_potential

int main()
{
    harmonic_potential::run();
    return 0;
}
