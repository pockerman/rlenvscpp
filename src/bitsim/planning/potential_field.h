#ifndef BITSIM_PLANNING_POTENTIAL_FIELD_H
#define BITSIM_PLANNING_POTENTIAL_FIELD_H

#include "bitsim/bitsim_types.h"
#include "bitsim/geometry/geom_point.h"
#include "bitsim/worlds/box_world.h"

#include <array>
#include <random>
#include <vector>

namespace bitsim
{
namespace planning
{

/**
 * @class PotentialField
 * @ingroup bitsim_planning
 * @brief An artificial potential field over a worlds::BoxWorld, and a planner that rolls down it.
 *
 * The goal pulls and the obstacles push. The potential is the sum of
 *
 * - an attractive potential that grows with the distance d to the goal: quadratic,
 *   0.5 zeta d^2, up to d_star, and conic, zeta d_star d - 0.5 zeta d_star^2, beyond, so that the
 *   pull is never stronger than zeta d_star far away;
 * - a repulsive potential for every obstacle and outer wall closer than rho_0:
 *   0.5 eta (1/rho - 1/rho_0)^2, where rho is the clearance, the distance from the robot's
 *   edge to the obstacle. It is zero beyond rho_0 and grows without bound as rho goes to zero.
 *
 * The force is minus the gradient of the potential. plan() follows it in steps of a fixed length
 * until the robot is within goal_tolerance of the goal. Where the pull and the pushes cancel the
 * robot stops in a local minimum short of the goal; plan() then takes random walks out of it, up
 * to max_escapes times, after the randomized potential field planner of Barraquand and Latombe.
 * Each time the robot falls back into a minimum it has been in before, the next walk out of it
 * is twice as long, so that it can leave a wide basin as well as a shallow one.
 *
 * Unlike a grid search or a tree, the field needs no map built in advance: the force at a point
 * depends only on the obstacles near it, so it can be computed as fast as a robot can sense.
 */
class PotentialField
{
  public:
    using Point = geometry::GeomPoint<2>;

    struct Parameters
    {
        real_t zeta{1.0};            ///< the attractive gain
        real_t d_star{2.0};          ///< where the attraction turns from quadratic to conic [m]
        real_t eta{0.05};            ///< the repulsive gain
        real_t rho_0{0.5};           ///< the influence distance of an obstacle [m]
        real_t step{0.02};           ///< how far the robot moves per step [m]
        real_t goal_tolerance{0.05}; ///< close enough to the goal [m]
        uint_t max_steps{5000};      ///< steps before giving up, walks included
        uint_t stuck_window{50};     ///< steps over which progress is measured
        real_t stuck_distance{0.05}; ///< moving less than this over a window is being stuck [m]
        uint_t max_escapes{0};       ///< random walks out of local minima; zero is plain descent
        uint_t walk_steps{40};       ///< the steps of the first random walk out of a minimum
        real_t walk_step{0.1};       ///< the length of a step of a random walk [m]
        real_t same_minimum{0.2};    ///< minima closer than this are the same one [m]
        uint_t seed{42};             ///< for the random walks, so that a run can be repeated
    };

    enum class Status
    {
        REACHED,       ///< within goal_tolerance of the goal
        LOCAL_MINIMUM, ///< stuck, and no escapes left
        MAX_STEPS      ///< out of steps
    };

    struct Result
    {
        Status status;
        std::vector<Point> path;   ///< every point the robot visited, the start first
        uint_t n_steps;            ///< descent and walk steps taken
        uint_t n_escapes;          ///< random walks taken
        std::vector<Point> minima; ///< where the robot got stuck, in order
    };

    ///
    /// @param world The obstacles, outer walls, robot radius and goal
    /// @param parameters The gains, and how to follow the field
    ///
    PotentialField(const worlds::BoxWorld &world, const Parameters &parameters);

    PotentialField(const worlds::BoxWorld &world) : PotentialField(world, Parameters{}) {}

    ///
    /// @brief The attractive potential at p
    ///
    real_t attractive_potential(const Point &p) const;

    ///
    /// @brief The repulsive potential at p, summed over the obstacles and walls; infinite where
    /// the robot would touch one
    ///
    real_t repulsive_potential(const Point &p) const;

    ///
    /// @brief The total potential at p
    ///
    real_t potential(const Point &p) const
    {
        return attractive_potential(p) + repulsive_potential(p);
    }

    ///
    /// @brief The attractive force at p, minus the gradient of the attractive potential
    ///
    Point attractive_force(const Point &p) const;

    ///
    /// @brief The repulsive force at p, minus the gradient of the repulsive potential
    ///
    Point repulsive_force(const Point &p) const;

    ///
    /// @brief The total force at p
    ///
    Point force(const Point &p) const;

    ///
    /// @brief The clearance at p: the distance from the robot's edge to the nearest obstacle or
    /// outer wall, negative if it overlaps one [m]
    ///
    real_t clearance(const Point &p) const;

    ///
    /// @brief Follow the force from start to the goal of the world
    ///
    Result plan(const Point &start);

    ///
    /// @brief Follow the force from the start of the world
    ///
    Result plan() { return plan(world_.start()); }

    const Parameters &parameters() const noexcept { return p_; }
    const worlds::BoxWorld &world() const noexcept { return world_; }

    ///
    /// @brief The path with its loops cut out: whenever the path comes back within cell of a
    /// point it has already passed, everything in between is dropped. A path that took random
    /// walks crosses itself many times; what remains is the way the walks found
    ///
    static std::vector<Point> remove_loops(const std::vector<Point> &path, real_t cell);

    ///
    /// @brief The length of a path [m]
    ///
    static real_t length(const std::vector<Point> &path);

  private:
    // The nearest point to p of every obstacle and outer wall closer than rho_0 + radius, with
    // its distance from p's centre
    struct Nearest
    {
        Point c;
        real_t distance;
    };
    std::vector<Nearest> nearby_(const Point &p, real_t reach) const;

    worlds::BoxWorld world_;
    Parameters p_;
    std::mt19937 rng_;
};

} // namespace planning
} // namespace bitsim

#endif // BITSIM_PLANNING_POTENTIAL_FIELD_H
