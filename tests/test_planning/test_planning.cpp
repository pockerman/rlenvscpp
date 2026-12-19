#include "bitsim/bitsim_types.h"
#include "bitsim/planning/adaptive_occupancy_map.h"
#include "bitsim/worlds/box_world.h"
#include "bitsim/planning/grid_search.h"
#include "bitsim/planning/mesh_search.h"
#include "bitsim/planning/occupancy_grid.h"
#include "bitsim/planning/potential_field.h"
#include "bitsim/planning/probability_grid.h"
#include "bitsim/planning/rrt.h"

#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <vector>

namespace
{
using bitsim::real_t;
using namespace bitsim::planning;
using bitsim::worlds::BoxWorld;

// A 20 x 20 grid of 0.1 m cells with a wall across the middle and a gap at the top
OccupancyGrid wall_with_a_gap()
{
    OccupancyGrid grid(20, 20, 0.1);
    grid.add_rectangle(0.95, 0.0, 1.05, 1.6);
    return grid;
}
} // namespace

TEST(TestOccupancyGrid, CellsAndWorld)
{
    OccupancyGrid grid(10, 5, 0.2, -1.0, -0.5);
    EXPECT_EQ(grid.to_cell(-1.0, -0.5), (GridCell{0, 0}));
    EXPECT_EQ(grid.to_cell(0.99, 0.49), (GridCell{9, 4}));
    EXPECT_FALSE(grid.in_bounds(grid.to_cell(1.01, 0.0)));
    const auto p = grid.to_world({2, 1});
    EXPECT_NEAR(p[0], -0.5, 1.0e-12);
    EXPECT_NEAR(p[1], -0.2, 1.0e-12);
    EXPECT_THROW(OccupancyGrid(0, 1, 1.0), std::invalid_argument);
}

TEST(TestOccupancyGrid, ObstaclesAndNeighbours)
{
    OccupancyGrid grid(5, 5, 1.0);
    EXPECT_EQ(grid.neighbours({2, 2}).size(), 8u);
    EXPECT_EQ(grid.neighbours({2, 2}, false).size(), 4u);
    EXPECT_EQ(grid.neighbours({0, 0}).size(), 3u);

    // An occupied cell to the right also blocks the two diagonals past its corners
    grid.set_occupied({3, 2});
    EXPECT_FALSE(grid.is_free({3, 2}));
    EXPECT_EQ(grid.neighbours({2, 2}).size(), 5u);

    grid.add_circle(0.5, 4.5, 0.6);
    EXPECT_FALSE(grid.is_free({0, 4}));
    EXPECT_TRUE(grid.is_free({1, 3}));
    EXPECT_EQ(grid.n_occupied(), 2u);
}

TEST(TestAStar, FindsTheShortestPathAroundAWall)
{
    const auto grid = wall_with_a_gap();
    const GridCell start = grid.to_cell(0.25, 0.25);
    const GridCell goal = grid.to_cell(1.75, 0.25);

    const auto result = a_star_grid(grid, start, goal);
    ASSERT_TRUE(result.found);
    EXPECT_EQ(result.path.front(), start);
    EXPECT_EQ(result.path.back(), goal);
    for (std::size_t i = 1; i < result.path.size(); ++i)
    {
        EXPECT_TRUE(grid.is_free(result.path[i]));
        EXPECT_LE(std::abs(result.path[i].col - result.path[i - 1].col), 1);
        EXPECT_LE(std::abs(result.path[i].row - result.path[i - 1].row), 1);
    }

    // Dijkstra finds a path as short, and expands more cells to do it
    const auto dijkstra = a_star_grid(grid, start, goal, true, 0.0);
    ASSERT_TRUE(dijkstra.found);
    EXPECT_NEAR(dijkstra.cost, result.cost, 1.0e-9);
    EXPECT_GT(dijkstra.n_expanded, result.n_expanded);
}

TEST(TestAStar, NoPathThroughAClosedWall)
{
    OccupancyGrid grid(10, 10, 1.0);
    grid.add_rectangle(4.5, 0.0, 5.5, 10.0);
    EXPECT_FALSE(a_star_grid(grid, {1, 1}, {8, 8}).found);
    EXPECT_FALSE(a_star_grid(grid, {5, 5}, {8, 8}).found); // starts in the wall
}

TEST(TestAStar, WorksOnAnyGraph)
{
    // 0 - 1 - 3 costs 2 + 2, 0 - 2 - 3 costs 1 + 5
    const std::vector<std::vector<int>> edges{{1, 2}, {3}, {3}, {}};
    const auto cost = [](int a, int b)
    {
        if (a == 0)
        {
            return b == 1 ? 2.0 : 1.0;
        }
        return a == 1 ? 2.0 : 5.0;
    };
    const auto result = a_star(
        0, 3, [&edges](int n) { return edges[n]; }, cost, [](int, int) { return 0.0; });
    ASSERT_TRUE(result.found);
    EXPECT_EQ(result.path, (std::vector<int>{0, 1, 3}));
    EXPECT_DOUBLE_EQ(result.cost, 4.0);
}

TEST(TestBoxWorld, FreeSpaceAndGrid)
{
    const auto world = BoxWorld::warehouse();
    EXPECT_DOUBLE_EQ(world.width(), 8.0);
    EXPECT_DOUBLE_EQ(world.height(), 5.0);
    EXPECT_EQ(world.obstacles().size(), 5u);

    // the start and goal are free, a point inside a shelf is not, and the robot keeps clear of it
    EXPECT_TRUE(world.is_free(world.start()));
    EXPECT_TRUE(world.is_free(world.goal()));
    EXPECT_FALSE(world.is_free({1.75, 2.5})); // inside the first shelf
    EXPECT_FALSE(world.is_free({1.4, 2.5}));  // within the robot radius of it
    EXPECT_FALSE(world.is_free({0.1, 0.1}));  // too close to the wall
    EXPECT_TRUE(world.is_free({2.6, 2.5}));   // the aisle beside the shelf, robot radius clear

    const auto grown = world.occupancy_grid(0.1);
    const auto obstacles = world.occupancy_grid(0.1, 0.0);
    EXPECT_EQ(grown.n_cols(), 80u);
    EXPECT_EQ(grown.n_rows(), 50u);
    EXPECT_GT(grown.n_occupied(), obstacles.n_occupied()); // growing adds cells
    EXPECT_TRUE(grown.is_free(grown.to_cell(world.start()[0], world.start()[1])));

    EXPECT_THROW(BoxWorld(0.0, 1.0, {}, 0.1, {0, 0}, {1, 1}), std::invalid_argument);
}

TEST(TestLineOfSight, ClearAndBlocked)
{
    OccupancyGrid grid(10, 10, 1.0);
    EXPECT_TRUE(line_of_sight(grid, {0, 0}, {9, 9}));
    grid.add_rectangle(4.5, 0.0, 5.5, 10.0); // a wall down the middle
    EXPECT_FALSE(line_of_sight(grid, {0, 5}, {9, 5}));
    EXPECT_TRUE(line_of_sight(grid, {0, 0}, {3, 9})); // stays on the free side
}

TEST(TestBfs, FindsAPathWithTheFewestMoves)
{
    const auto grid = wall_with_a_gap();
    const GridCell start = grid.to_cell(0.25, 0.25);
    const GridCell goal = grid.to_cell(1.75, 0.25);

    const auto result = bfs_grid(grid, start, goal);
    ASSERT_TRUE(result.found);
    EXPECT_EQ(result.path.front(), start);
    EXPECT_EQ(result.path.back(), goal);
    EXPECT_GT(result.cost, 0.0);
    for (std::size_t i = 1; i < result.path.size(); ++i)
    {
        EXPECT_TRUE(grid.is_free(result.path[i]));
        EXPECT_LE(std::abs(result.path[i].col - result.path[i - 1].col), 1);
        EXPECT_LE(std::abs(result.path[i].row - result.path[i - 1].row), 1);
    }

    OccupancyGrid closed(10, 10, 1.0);
    closed.add_rectangle(4.5, 0.0, 5.5, 10.0);
    EXPECT_FALSE(bfs_grid(closed, {1, 1}, {8, 8}).found);
}

TEST(TestThetaStar, FindsAShorterAnyAnglePath)
{
    const auto grid = wall_with_a_gap();
    const GridCell start = grid.to_cell(0.25, 0.25);
    const GridCell goal = grid.to_cell(1.75, 0.25);

    const auto theta = theta_star_grid(grid, start, goal);
    ASSERT_TRUE(theta.found);
    EXPECT_EQ(theta.path.front(), start);
    EXPECT_EQ(theta.path.back(), goal);

    // the straight segments between the path's corners are clear of obstacles
    for (std::size_t i = 1; i < theta.path.size(); ++i)
    {
        EXPECT_TRUE(line_of_sight(grid, theta.path[i - 1], theta.path[i]));
    }

    // an any-angle path is no longer than the grid path of A*
    const auto a_star = a_star_grid(grid, start, goal);
    ASSERT_TRUE(a_star.found);
    EXPECT_LE(theta.cost, a_star.cost + 1.0e-9);

    EXPECT_FALSE(theta_star_grid(grid, start, grid.to_cell(0.95, 0.05)).found); // goal in the wall
}

TEST(TestBoxWorld, RayCast)
{
    // a 10 x 4 room with one box from x = 6 to 7
    const BoxWorld world(10.0, 4.0, {{6.0, 1.0, 7.0, 3.0}}, 0.0, {1.0, 2.0}, {9.0, 2.0});

    // along +x from (1, 2) the box is the first thing hit, at x = 6
    const auto to_box = world.ray_cast({1.0, 2.0}, 0.0, 20.0);
    EXPECT_TRUE(to_box.hit);
    EXPECT_NEAR(to_box.distance, 5.0, 1.0e-9);

    // along +y the outer wall at y = 4 is hit
    const auto to_wall = world.ray_cast({1.0, 2.0}, M_PI / 2.0, 20.0);
    EXPECT_TRUE(to_wall.hit);
    EXPECT_NEAR(to_wall.distance, 2.0, 1.0e-9);

    // along -x the wall at x = 0, but out of reach
    const auto short_reach = world.ray_cast({1.0, 2.0}, M_PI, 0.5);
    EXPECT_FALSE(short_reach.hit);
    EXPECT_DOUBLE_EQ(short_reach.distance, 0.5);

    // past the box: from beyond it, along +x, the wall at x = 10
    const auto past = world.ray_cast({8.0, 2.0}, 0.0, 20.0);
    EXPECT_NEAR(past.distance, 2.0, 1.0e-9);
}

TEST(TestProbabilityGrid, BeamsMarkFreeAndOccupied)
{
    ProbabilityGrid grid(20, 5, 0.1);
    const GridCell start{0, 2};
    const GridCell end{10, 2};
    EXPECT_FALSE(grid.is_known(end));
    EXPECT_DOUBLE_EQ(grid.probability(end), 0.5);

    // a beam along the row that hits something at cell 10
    for (int i = 0; i < 5; ++i)
    {
        grid.integrate_beam(grid.to_world(start), grid.to_world(end), true);
    }
    EXPECT_GT(grid.probability(end), 0.9);    // the hit cell is occupied
    EXPECT_LT(grid.probability({5, 2}), 0.2); // the cells along the beam are free
    EXPECT_FALSE(grid.is_known({15, 2}));     // beyond the hit, unseen
    EXPECT_FALSE(grid.is_known({5, 4}));      // off the beam, unseen

    // the probability is clamped, however many beams agree
    for (int i = 0; i < 100; ++i)
    {
        grid.integrate_beam(grid.to_world(start), grid.to_world(end), true);
    }
    EXPECT_NEAR(grid.probability(end), 0.97, 1.0e-9);

    // a miss marks the whole beam free, its end too
    ProbabilityGrid miss(20, 5, 0.1);
    miss.integrate_beam(miss.to_world(start), miss.to_world(end), false);
    EXPECT_LT(miss.probability(end), 0.5);

    // thresholding: unknown cells are occupied only if asked
    const auto safe = grid.to_occupancy_grid(0.5, true);
    const auto open = grid.to_occupancy_grid(0.5, false);
    EXPECT_FALSE(safe.is_free(end));
    EXPECT_TRUE(safe.is_free({5, 2}));
    EXPECT_FALSE(safe.is_free({15, 2})); // unknown, blocked
    EXPECT_TRUE(open.is_free({15, 2}));  // unknown, left open

    EXPECT_THROW(ProbabilityGrid(0, 1, 0.1), std::invalid_argument);
    ProbabilityGrid::Parameters bad;
    bad.p_miss = 0.6;
    EXPECT_THROW(ProbabilityGrid(2, 2, 0.1, 0.0, 0.0, bad), std::invalid_argument);
}

TEST(TestProbabilityGrid, ScanOfARoomRecoversItsWalls)
{
    // scan a room from inside: the walls come out occupied, the floor free. The map reaches past
    // the walls so they land inside it, and the walls sit mid-cell, away from cell boundaries
    const BoxWorld world(4.05, 3.05, {}, 0.0, {2.0, 1.5}, {2.0, 1.5});
    ProbabilityGrid grid(50, 40, 0.1, -0.5, -0.5);
    std::vector<real_t> bearings;
    std::vector<real_t> ranges;
    for (int i = 0; i < 360; ++i)
    {
        const real_t a = 2.0 * M_PI * i / 360.0;
        bearings.push_back(a);
        ranges.push_back(world.ray_cast({2.0, 1.5}, a, 10.0).distance);
    }
    for (int k = 0; k < 3; ++k)
    {
        grid.integrate_scan({2.0, 1.5, 0.0}, bearings, ranges, 10.0);
    }
    EXPECT_GT(grid.probability(grid.to_cell(4.05, 1.5)), 0.5); // the right wall
    EXPECT_GT(grid.probability(grid.to_cell(2.0, 3.05)), 0.5); // the top wall
    EXPECT_FALSE(grid.is_known(grid.to_cell(4.35, 1.5)));      // behind the wall, never seen
    EXPECT_LT(grid.probability(grid.to_cell(3.0, 1.5)), 0.5);  // the floor
    EXPECT_LT(grid.probability(grid.to_cell(1.0, 0.8)), 0.5);
}

TEST(TestRRT, ReachesTheGoalThroughTheGap)
{
    const auto grid = wall_with_a_gap();
    const auto is_free = [&grid](const RRT::Point &p)
    { return grid.is_free(grid.to_cell(p[0], p[1])); };
    RRT rrt({0.0, 0.0}, {2.0, 2.0}, is_free, {});

    ASSERT_TRUE(rrt.plan({0.25, 0.25}, {1.75, 0.25}));
    const auto path = rrt.path();
    ASSERT_GE(path.size(), 3u);
    EXPECT_DOUBLE_EQ(path.front()[0], 0.25);
    EXPECT_DOUBLE_EQ(path.back()[0], 1.75);
    for (std::size_t i = 1; i < path.size(); ++i)
    {
        EXPECT_TRUE(rrt.is_segment_free(path[i - 1], path[i]));
    }
    // It has to go up through the gap, so it is longer than the straight line
    EXPECT_GT(RRT::length(path), 2.0);

    // A shortcut path is no longer, and still free
    const auto shorter = rrt.shortcut(path);
    EXPECT_LE(RRT::length(shorter), RRT::length(path) + 1.0e-12);
    EXPECT_LE(shorter.size(), path.size());
    for (std::size_t i = 1; i < shorter.size(); ++i)
    {
        EXPECT_TRUE(rrt.is_segment_free(shorter[i - 1], shorter[i]));
    }

    // The same seed grows the same tree
    RRT again({0.0, 0.0}, {2.0, 2.0}, is_free, {});
    again.plan({0.25, 0.25}, {1.75, 0.25});
    EXPECT_EQ(again.tree().size(), rrt.tree().size());
}

TEST(TestRRT, GivesUpWhenThereIsNoWay)
{
    OccupancyGrid grid(20, 20, 0.1);
    grid.add_rectangle(0.95, 0.0, 1.05, 2.0);
    const auto is_free = [&grid](const RRT::Point &p)
    { return grid.is_free(grid.to_cell(p[0], p[1])); };
    RRT::Parameters parameters;
    parameters.max_iterations = 500;
    RRT rrt({0.0, 0.0}, {2.0, 2.0}, is_free, parameters);
    EXPECT_FALSE(rrt.plan({0.25, 0.25}, {1.75, 0.25}));
    EXPECT_TRUE(rrt.path().empty());
    EXPECT_EQ(rrt.n_iterations(), 500u);
}

namespace
{
// A 6 x 4 m room with a cup open towards the start and the goal behind it
BoxWorld cup_world()
{
    return BoxWorld(6.0, 4.0,
                    {
                        {3.0, 1.0, 3.3, 3.0},
                        {2.3, 1.0, 3.0, 1.3},
                        {2.3, 2.7, 3.0, 3.0},
                    },
                    0.2, {0.6, 2.0}, {5.4, 2.0});
}
} // namespace

TEST(TestPotentialField, PotentialsAndForces)
{
    const BoxWorld world(6.0, 4.0, {{2.5, 1.5, 3.5, 2.5}}, 0.2, {0.5, 0.5}, {5.0, 3.0});
    PotentialField::Parameters parameters;
    parameters.d_star = 1.0;
    const PotentialField field(world, parameters);

    // quadratic near the goal, conic beyond d_star, and zero at the goal
    EXPECT_DOUBLE_EQ(field.attractive_potential(world.goal()), 0.0);
    EXPECT_DOUBLE_EQ(field.attractive_potential({4.5, 3.0}), 0.5 * 0.25);
    EXPECT_DOUBLE_EQ(field.attractive_potential({2.0, 3.0}), 3.0 - 0.5);
    const auto far = field.attractive_force({2.0, 3.0});
    EXPECT_NEAR(far[0], 1.0, 1.0e-12); // the pull is capped at zeta d_star
    EXPECT_NEAR(far[1], 0.0, 1.0e-12);

    // no push beyond rho_0, an unbounded one as the robot touches the box
    EXPECT_DOUBLE_EQ(field.repulsive_potential({1.0, 3.0}), 0.0);
    EXPECT_GT(field.repulsive_potential({2.25, 2.0}), 0.0);
    EXPECT_TRUE(std::isinf(field.repulsive_potential({2.35, 2.0})));
    EXPECT_NEAR(field.clearance({2.0, 2.0}), 0.3, 1.0e-12);
    EXPECT_LT(field.clearance({3.0, 2.0}), 0.0); // inside the box

    // the force is minus the gradient of the potential
    for (const PotentialField::Point p : {PotentialField::Point{2.1, 2.0}, {2.8, 2.85}, {4.0, 1.0}})
    {
        const real_t h = 1.0e-6;
        const auto f = field.force(p);
        const real_t dx =
            (field.potential({p[0] + h, p[1]}) - field.potential({p[0] - h, p[1]})) / (2.0 * h);
        const real_t dy =
            (field.potential({p[0], p[1] + h}) - field.potential({p[0], p[1] - h})) / (2.0 * h);
        EXPECT_NEAR(f[0], -dx, 1.0e-5);
        EXPECT_NEAR(f[1], -dy, 1.0e-5);
    }
}

TEST(TestPotentialField, ReachesTheGoalOfAnOpenRoom)
{
    const BoxWorld world(6.0, 4.0, {{2.5, 1.5, 3.5, 2.5}}, 0.2, {0.5, 0.5}, {5.0, 3.0});
    PotentialField field(world);
    const auto result = field.plan();
    ASSERT_EQ(result.status, PotentialField::Status::REACHED);
    EXPECT_EQ(result.n_escapes, 0u);
    EXPECT_LE(std::hypot(result.path.back()[0] - 5.0, result.path.back()[1] - 3.0),
              field.parameters().goal_tolerance);
    for (const auto &p : result.path)
    {
        EXPECT_GT(field.clearance(p), 0.0);
    }
}

TEST(TestPotentialField, StuckInACupUntilItWalksOut)
{
    const auto world = cup_world();
    PotentialField::Parameters parameters;
    parameters.rho_0 = 0.25;
    PotentialField plain(world, parameters);
    const auto stuck = plain.plan();
    ASSERT_EQ(stuck.status, PotentialField::Status::LOCAL_MINIMUM);
    ASSERT_EQ(stuck.minima.size(), 1u);
    EXPECT_GT(stuck.path.back()[0], 2.3); // inside the cup
    EXPECT_LT(stuck.path.back()[0], 3.0);

    parameters.max_escapes = 50;
    parameters.max_steps = 100000;
    PotentialField walking(world, parameters);
    const auto out = walking.plan();
    ASSERT_EQ(out.status, PotentialField::Status::REACHED);
    EXPECT_GE(out.n_escapes, 1u);
    for (const auto &p : out.path)
    {
        EXPECT_GT(walking.clearance(p), 0.0);
    }

    // the same seed walks the same way
    const auto again = walking.plan();
    EXPECT_EQ(again.n_steps, out.n_steps);
    EXPECT_EQ(again.path.size(), out.path.size());
}

TEST(TestPotentialField, RemoveLoops)
{
    // out along x, a loop up and back, and on along x
    const std::vector<PotentialField::Point> path{{0.0, 0.0},   {1.0, 0.0}, {1.0, 1.0}, {2.0, 1.0},
                                                  {1.05, 0.05}, {2.0, 0.0}, {3.0, 0.0}};
    const auto kept = PotentialField::remove_loops(path, 0.5);
    ASSERT_EQ(kept.size(), 4u);
    EXPECT_DOUBLE_EQ(kept[1][0], 1.0);
    EXPECT_DOUBLE_EQ(kept[1][1], 0.0);
    EXPECT_DOUBLE_EQ(kept[2][0], 2.0);
    EXPECT_DOUBLE_EQ(kept[2][1], 0.0);
    EXPECT_DOUBLE_EQ(PotentialField::length(kept), 3.0);
    EXPECT_THROW(PotentialField::remove_loops(path, 0.0), std::invalid_argument);
}

TEST(TestPotentialField, RejectsBadParameters)
{
    const auto world = cup_world();
    PotentialField::Parameters parameters;
    parameters.rho_0 = 0.0;
    EXPECT_THROW(PotentialField(world, parameters), std::invalid_argument);
    parameters = {};
    parameters.eta = -1.0;
    EXPECT_THROW(PotentialField(world, parameters), std::invalid_argument);
}

namespace
{
using bitsim::uint_t;
using bitsim::mesh::Point;

// Whether the interiors of the element and of the rectangle overlap
bool overlaps(const AdaptiveOccupancyMap &map, uint_t e, real_t x0, real_t y0, real_t x1, real_t y1)
{
    const auto b = map.mesh().bounds(e);
    return b[0][0] < x1 && b[1][0] > x0 && b[0][1] < y1 && b[1][1] > y0;
}

// Every point of the path, sampled every centimetre, keeps the robot clear of the world
void expect_clear(const BoxWorld &world, const MeshPath &path)
{
    ASSERT_TRUE(path.found);
    ASSERT_GE(path.points.size(), 2u);
    EXPECT_EQ(path.points.front(), world.start());
    EXPECT_EQ(path.points.back(), world.goal());
    real_t length = 0.0;
    for (std::size_t i = 1; i < path.points.size(); ++i)
    {
        const Point &a = path.points[i - 1];
        const Point &b = path.points[i];
        const real_t d = std::hypot(b[0] - a[0], b[1] - a[1]);
        length += d;
        const int n = 1 + static_cast<int>(d / 0.01);
        for (int k = 0; k <= n; ++k)
        {
            const real_t t = static_cast<real_t>(k) / n;
            const Point p{a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])};
            // just inside the radius: the free space is closed, so the path may touch its edge
            ASSERT_TRUE(world.is_free(p, world.robot_radius() - 1.0e-9))
                << "segment " << i << " at (" << p[0] << ", " << p[1] << ")";
        }
    }
    EXPECT_NEAR(path.length, length, 1.0e-9);
}
} // namespace

TEST(TestAdaptiveOccupancyMap, RefinesOnlyNearTheObstacles)
{
    // 4 x 4 roots of 1 m, split down to 12.5 cm around a shelf
    AdaptiveOccupancyMap map(4, 4, 1.0, 0.125);
    map.add_rectangle(1.3, 1.3, 1.7, 2.7);
    const auto &mesh = map.mesh();

    EXPECT_EQ(mesh.max_level(), 3u);
    EXPECT_LT(mesh.n_elements(), 16u * 64u / 4u);
    EXPECT_TRUE(mesh.is_balanced());
    // far from the shelf the roots stay whole
    EXPECT_EQ(mesh.element(map.find_element({3.5, 3.5})).level, 0u);
    EXPECT_EQ(mesh.element(map.find_element({3.5, 0.5})).level, 0u);
    // inside it and on its edge, occupied
    EXPECT_FALSE(map.is_free(Point{1.5, 2.0}));
    EXPECT_FALSE(map.is_free(Point{1.31, 1.31}));
    EXPECT_TRUE(map.is_free(Point{1.1, 2.0}));
    EXPECT_TRUE(map.is_free(Point{0.5, 0.5}));

    // occupancy is conservative: no free element overlaps the shelf, and an occupied element
    // is either inside it or at most min_size across
    for (uint_t e = 0; e < mesh.n_elements(); ++e)
    {
        const auto b = mesh.bounds(e);
        if (map.is_free(e))
        {
            EXPECT_FALSE(overlaps(map, e, 1.3, 1.3, 1.7, 2.7)) << "element " << e;
        }
        else
        {
            EXPECT_TRUE(overlaps(map, e, 1.3, 1.3, 1.7, 2.7));
            EXPECT_LE(b[1][0] - b[0][0], 0.125);
        }
    }
    EXPECT_GT(map.n_occupied(), 0u);
}

TEST(TestAdaptiveOccupancyMap, Circles)
{
    AdaptiveOccupancyMap map(2, 2, 1.0, 0.0625);
    map.add_circle(1.0, 1.0, 0.4);
    const auto &mesh = map.mesh();
    EXPECT_EQ(mesh.max_level(), 4u);
    EXPECT_FALSE(map.is_free(Point{1.0, 1.0}));
    EXPECT_TRUE(map.is_free(Point{0.1, 0.1}));
    for (uint_t e = 0; e < mesh.n_elements(); ++e)
    {
        if (!map.is_free(e))
        {
            continue;
        }
        // the corner of a free element nearest the centre is outside the disc
        const auto b = mesh.bounds(e);
        const real_t dx = std::max({b[0][0] - 1.0, 0.0, 1.0 - b[1][0]});
        const real_t dy = std::max({b[0][1] - 1.0, 0.0, 1.0 - b[1][1]});
        EXPECT_GE(std::hypot(dx, dy), 0.4) << "element " << e;
    }
}

TEST(TestAdaptiveOccupancyMap, RejectsBadSizes)
{
    EXPECT_THROW(AdaptiveOccupancyMap(0, 1, 1.0, 0.5), std::invalid_argument);
    EXPECT_THROW(AdaptiveOccupancyMap(1, 1, 0.0, 0.5), std::invalid_argument);
    EXPECT_THROW(AdaptiveOccupancyMap(1, 1, 1.0, 0.0), std::invalid_argument);
    EXPECT_THROW(AdaptiveOccupancyMap(1, 1, 1.0, 2.0), std::invalid_argument);
    EXPECT_THROW(AdaptiveOccupancyMap(1, 1, 1.0, 1.0e-9), std::invalid_argument);
}

TEST(TestAdaptiveOccupancyMap, LineOfSight)
{
    // 2 x 2 roots that are not split: the lower left and upper right are occupied
    AdaptiveOccupancyMap map(2, 2, 1.0, 1.0);
    map.add_rectangle(0.1, 0.1, 0.9, 0.9);
    map.add_rectangle(1.1, 1.1, 1.9, 1.9);
    ASSERT_EQ(map.n_occupied(), 2u);

    EXPECT_TRUE(map.line_of_sight({0.5, 1.5}, {0.5, 1.2}));
    EXPECT_FALSE(map.line_of_sight({0.5, 1.5}, {1.5, 1.5}));
    // exactly through the corner between the two occupied roots: no slipping between them
    EXPECT_FALSE(map.line_of_sight({0.5, 1.5}, {1.5, 0.5}));
    EXPECT_FALSE(map.line_of_sight({0.5, 1.5}, {5.0, 5.0})); // outside the map

    // with nothing in the way, through the same corner and across refined elements
    AdaptiveOccupancyMap open(2, 2, 1.0, 0.25);
    EXPECT_TRUE(open.line_of_sight({0.5, 1.5}, {1.5, 0.5}));
    open.add_circle(1.5, 1.5, 0.2);
    EXPECT_TRUE(open.line_of_sight({0.1, 0.1}, {1.9, 0.3}));
    EXPECT_TRUE(open.line_of_sight({1.9, 1.1}, {1.9, 1.9}));
    EXPECT_FALSE(open.line_of_sight({1.0, 1.0}, {1.9, 1.9}));
}

TEST(TestMeshSearch, TheWarehouse)
{
    const BoxWorld world = BoxWorld::warehouse();
    const AdaptiveOccupancyMap map = world.adaptive_map(1.0, 0.125);
    // far fewer elements than a uniform grid of the finest size, 64 x 40
    EXPECT_LT(map.mesh().n_elements(), 64u * 40u / 2u);

    const MeshPath a_star = a_star_mesh(map, world.start(), world.goal());
    const MeshPath dijkstra = a_star_mesh(map, world.start(), world.goal(), 0.0);
    const MeshPath bfs = bfs_mesh(map, world.start(), world.goal());
    const MeshPath theta = theta_star_mesh(map, world.start(), world.goal());
    expect_clear(world, a_star);
    expect_clear(world, dijkstra);
    expect_clear(world, bfs);
    expect_clear(world, theta);

    // the straight line is about 7.3 m, but the door and the shelves are in the way
    EXPECT_GT(theta.length, 7.3);
    EXPECT_LT(theta.length, a_star.length);
    EXPECT_LE(a_star.n_expanded, dijkstra.n_expanded);
    EXPECT_EQ(a_star.elements.front(), map.find_element(world.start()));
    EXPECT_EQ(a_star.elements.back(), map.find_element(world.goal()));
    for (std::size_t i = 1; i < theta.points.size(); ++i)
    {
        EXPECT_TRUE(map.line_of_sight(theta.points[i - 1], theta.points[i]));
    }
}

TEST(TestMeshSearch, NoPath)
{
    const BoxWorld world = BoxWorld::warehouse();
    // a robot too wide for the door
    const AdaptiveOccupancyMap wide = world.adaptive_map(1.0, 0.125, 0.45);
    EXPECT_FALSE(a_star_mesh(wide, world.start(), world.goal()).found);
    EXPECT_FALSE(bfs_mesh(wide, world.start(), world.goal()).found);
    EXPECT_FALSE(theta_star_mesh(wide, world.start(), world.goal()).found);

    // a start inside a shelf, and a goal outside the map
    const AdaptiveOccupancyMap map = world.adaptive_map(1.0, 0.125);
    const MeshPath in_shelf = a_star_mesh(map, {1.75, 2.0}, world.goal());
    EXPECT_FALSE(in_shelf.found);
    EXPECT_TRUE(in_shelf.points.empty());
    EXPECT_FALSE(theta_star_mesh(map, world.start(), {9.0, 1.0}).found);
}
