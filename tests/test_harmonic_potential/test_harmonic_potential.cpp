#include "bitsim/bitsim_types.h"
#include "bitsim/planning/adaptive_occupancy_map.h"
#include "bitsim/worlds/box_world.h"
#include "bitsim/planning/harmonic_potential.h"
#include "bitsim/planning/potential_field.h"

#include <gtest/gtest.h>

#include <cmath>
#include <set>
#include <stdexcept>
#include <vector>

namespace
{
using bitsim::real_t;
using bitsim::uint_t;
using bitsim::mesh::Point;
namespace mesh = bitsim::mesh;
using namespace bitsim::planning;
using bitsim::worlds::BoxWorld;

using Obstacles = HarmonicPotential::Obstacles;

// The open room of the potential_field example
const BoxWorld ROOM(8.0, 5.0,
                    {
                        {2.0, 2.2, 3.0, 3.2},
                        {4.2, 0.6, 5.0, 1.8},
                        {5.0, 3.2, 5.8, 4.4},
                    },
                    0.25, {0.7, 0.7}, {7.2, 3.2});

// The cup of the potential_field example: its mouth faces the start, and the classic potential
// field rolls into it and stops
const BoxWorld CUP(8.0, 5.0,
                   {
                       {4.0, 1.0, 4.3, 4.0},
                       {3.0, 1.0, 4.0, 1.3},
                       {3.0, 3.7, 4.0, 4.0},
                   },
                   0.25, {0.7, 2.5}, {7.3, 2.5});

// Every point of the path, sampled every centimetre, keeps the robot clear of the world
void expect_clear(const BoxWorld &world, const HarmonicPotential::Result &result)
{
    ASSERT_EQ(result.status, HarmonicPotential::Status::REACHED);
    real_t length = 0.0;
    for (std::size_t i = 1; i < result.path.size(); ++i)
    {
        const Point &a = result.path[i - 1];
        const Point &b = result.path[i];
        const real_t d = std::hypot(b[0] - a[0], b[1] - a[1]);
        length += d;
        const int n = 1 + static_cast<int>(d / 0.01);
        for (int k = 0; k <= n; ++k)
        {
            const real_t t = static_cast<real_t>(k) / n;
            const Point p{a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])};
            ASSERT_TRUE(world.is_free(p, world.robot_radius() - 1.0e-9))
                << "step " << i << " at (" << p[0] << ", " << p[1] << ")";
        }
    }
    EXPECT_NEAR(result.length, length, 1.0e-9);
}

// No local minima: every node of the free space whose value was solved for has a node of one of
// its free elements that is strictly lower, so the potential falls from every node to the goal
void expect_no_local_minima(const AdaptiveOccupancyMap &map, const HarmonicPotential &potential)
{
    const auto &mesh = map.mesh();
    const auto &u = potential.values();
    std::vector<std::set<uint_t>> around(mesh.n_nodes());
    std::vector<bool> held(mesh.n_nodes(), false);
    std::vector<bool> free(mesh.n_nodes(), false);
    for (const auto &h : mesh.hanging_nodes())
    {
        held[h.node] = true; // set by its constraint, not solved for
    }
    const uint_t goal = map.find_element(potential.goal());
    const bool insulated = potential.obstacles() == Obstacles::INSULATED;
    for (uint_t e = 0; e < mesh.n_elements(); ++e)
    {
        const bool is_free = map.is_free(e);
        for (const uint_t a : mesh.element(e).nodes)
        {
            held[a] = held[a] || e == goal || (!insulated && !is_free);
            if (!is_free)
            {
                continue;
            }
            free[a] = true;
            for (const uint_t b : mesh.element(e).nodes)
            {
                if (a != b)
                {
                    around[a].insert(b);
                }
            }
        }
    }
    // with insulated obstacles, the one node held at 1: the maximum
    uint_t peak = mesh::INVALID_ID;
    if (insulated)
    {
        for (uint_t n = 0; n < mesh.n_nodes(); ++n)
        {
            peak = u[n] == 1.0 && free[n] ? n : peak;
        }
        ASSERT_NE(peak, mesh::INVALID_ID);
    }
    uint_t solved = 0;
    for (uint_t n = 0; n < mesh.n_nodes(); ++n)
    {
        if (held[n] || !free[n] || n == peak)
        {
            continue;
        }
        ++solved;
        EXPECT_GT(u[n], 0.0);
        EXPECT_LT(u[n], 1.0);
        real_t lowest = u[n];
        for (const uint_t m : around[n])
        {
            lowest = std::min(lowest, u[m]);
        }
        EXPECT_LT(lowest, u[n]) << "node " << n << " at (" << mesh.node(n)[0] << ", "
                                << mesh.node(n)[1] << ") is a local minimum";
    }
    EXPECT_GT(solved, 0u);
}
} // namespace

TEST(TestHarmonicPotential, InsulatedObstacles)
{
    const BoxWorld world = BoxWorld::warehouse();
    const AdaptiveOccupancyMap map = world.adaptive_map(1.0, 0.125);
    const HarmonicPotential potential(map, world.start(), world.goal());
    EXPECT_EQ(potential.obstacles(), Obstacles::INSULATED);
    // the start's nearest node is held at 1, so the start is just below it
    EXPECT_GT(potential.value(world.start()), 0.9);
    EXPECT_LE(potential.value(world.start()), 1.0);
    EXPECT_NEAR(potential.value(world.goal()), 0.0, 1.0e-12);
    // it falls steadily: halfway along, through the door, it is well away from both ends
    const real_t door = potential.value({3.6, 3.4});
    EXPECT_GT(door, 0.05);
    EXPECT_LT(door, 0.95);
    EXPECT_TRUE(std::isnan(potential.value({9.0, 1.0})));
}

TEST(TestHarmonicPotential, HasNoLocalMinima)
{
    for (const BoxWorld &world : {BoxWorld::warehouse(), CUP, ROOM})
    {
        const AdaptiveOccupancyMap map = world.adaptive_map(1.0, 0.125);
        expect_no_local_minima(map, HarmonicPotential(map, world.start(), world.goal()));
    }
    // held obstacles in an open room, where the potential is not flat
    const AdaptiveOccupancyMap room = ROOM.adaptive_map(1.0, 0.125);
    expect_no_local_minima(room,
                           HarmonicPotential(room, ROOM.start(), ROOM.goal(), Obstacles::HELD));
}

TEST(TestHarmonicPotential, ReachesTheGoalFromAnywhere)
{
    const BoxWorld world = BoxWorld::warehouse();
    const AdaptiveOccupancyMap map = world.adaptive_map(1.0, 0.125);

    const auto result = HarmonicPotential(map, world.start(), world.goal()).plan();
    expect_clear(world, result);
    EXPECT_EQ(result.path.front(), world.start());
    EXPECT_EQ(result.path.back(), world.goal());
    EXPECT_GT(result.length, 7.3);  // more than the straight line
    EXPECT_LT(result.length, 14.0); // but not a wander

    // every free start on a 1 m lattice, each its own potential
    uint_t starts = 0;
    for (real_t x = 0.5; x < 8.0; x += 1.0)
    {
        for (real_t y = 0.5; y < 5.0; y += 1.0)
        {
            if (!map.is_free(Point{x, y}))
            {
                continue;
            }
            ++starts;
            expect_clear(world, HarmonicPotential(map, {x, y}, world.goal()).plan());
        }
    }
    EXPECT_GT(starts, 20u);
}

TEST(TestHarmonicPotential, OutOfTheCupWhereThePotentialFieldIsTrapped)
{
    // the classic field rolls into the cup and stops
    PotentialField classic(CUP);
    EXPECT_EQ(classic.plan(CUP.start()).status, PotentialField::Status::LOCAL_MINIMUM);

    const AdaptiveOccupancyMap map = CUP.adaptive_map(1.0, 0.125);
    const auto result = HarmonicPotential(map, CUP.start(), CUP.goal()).plan();
    expect_clear(CUP, result);
    // it goes round the cup: above or below it
    bool round = false;
    for (const Point &p : result.path)
    {
        round = round || (p[0] > 3.0 && p[0] < 4.3 && (p[1] < 1.0 || p[1] > 4.0));
    }
    EXPECT_TRUE(round);
}

TEST(TestHarmonicPotential, HeldObstaclesWorkInTheOpenAndGoFlatBehindADoor)
{
    // in the open room the one potential leads to the goal
    const AdaptiveOccupancyMap room = ROOM.adaptive_map(1.0, 0.125);
    const HarmonicPotential open(room, ROOM.start(), ROOM.goal(), Obstacles::HELD);
    EXPECT_NEAR(open.value({2.5, 2.7}), 1.0, 1.0e-12); // inside a box
    expect_clear(ROOM, open.plan());

    // in the warehouse the start, behind the door, is at 1 to within rounding, and the
    // potential has no gradient to follow there
    const BoxWorld warehouse = BoxWorld::warehouse();
    const AdaptiveOccupancyMap map = warehouse.adaptive_map(1.0, 0.125);
    const HarmonicPotential flat(map, warehouse.start(), warehouse.goal(), Obstacles::HELD);
    EXPECT_NEAR(flat.value(warehouse.start()), 1.0, 1.0e-14);
    EXPECT_EQ(flat.plan().status, HarmonicPotential::Status::STUCK);
}

TEST(TestHarmonicPotential, NoWayToTheGoal)
{
    // a closed box round the start: the potential is 1 all through it, with nothing to follow
    AdaptiveOccupancyMap map(8, 5, 1.0, 0.125);
    map.add_rectangle(0.5, 0.5, 2.5, 0.75);
    map.add_rectangle(0.5, 2.25, 2.5, 2.5);
    map.add_rectangle(0.5, 0.5, 0.75, 2.5);
    map.add_rectangle(2.25, 0.5, 2.5, 2.5);
    EXPECT_EQ(HarmonicPotential(map, {1.5, 1.5}, {7.0, 4.0}).plan().status,
              HarmonicPotential::Status::STUCK);

    EXPECT_EQ(HarmonicPotential(map, {0.6, 0.6}, {7.0, 4.0}).plan().status,
              HarmonicPotential::Status::NOT_FREE);
    EXPECT_THROW(HarmonicPotential(map, {7.0, 4.0}, {0.6, 0.6}), std::invalid_argument);

    // out of steps
    HarmonicPotential::Parameters few;
    few.max_steps = 3;
    EXPECT_EQ(HarmonicPotential(map, {4.0, 1.0}, {7.0, 4.0}).plan(few).status,
              HarmonicPotential::Status::MAX_STEPS);
}
