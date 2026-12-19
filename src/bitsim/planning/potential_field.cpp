#include "bitsim/planning/potential_field.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <unordered_map>

namespace bitsim
{
namespace planning
{

namespace
{
// The clearance below which the repulsion is held at its value there, so that a point that
// touches an obstacle still gets a finite push away from it [m]
constexpr real_t MIN_CLEARANCE = 1.0e-3;
} // namespace

PotentialField::PotentialField(const worlds::BoxWorld &world, const Parameters &parameters)
    : world_(world), p_(parameters), rng_(parameters.seed)
{
    if (p_.zeta < 0.0 || p_.eta < 0.0)
    {
        throw std::invalid_argument("PotentialField: the gains must not be negative");
    }
    if (p_.d_star <= 0.0 || p_.rho_0 <= 0.0 || p_.step <= 0.0 || p_.goal_tolerance <= 0.0 ||
        p_.walk_step <= 0.0)
    {
        throw std::invalid_argument(
            "PotentialField: d_star, rho_0, step, goal_tolerance and walk_step must be positive");
    }
    if (p_.stuck_window == 0)
    {
        throw std::invalid_argument("PotentialField: stuck_window must be positive");
    }
}

std::vector<PotentialField::Nearest> PotentialField::nearby_(const Point &p, real_t reach) const
{
    std::vector<Nearest> out;
    const auto add = [&](const Point &c)
    {
        const real_t d = std::hypot(p[0] - c[0], p[1] - c[1]);
        if (d <= reach)
        {
            out.push_back({c, d});
        }
    };
    for (const auto &b : world_.obstacles())
    {
        add({std::clamp(p[0], b.x0, b.x1), std::clamp(p[1], b.y0, b.y1)});
    }
    // the outer walls
    add({0.0, p[1]});
    add({world_.width(), p[1]});
    add({p[0], 0.0});
    add({p[0], world_.height()});
    return out;
}

real_t PotentialField::clearance(const Point &p) const
{
    real_t best = std::numeric_limits<real_t>::infinity();
    for (const auto &n : nearby_(p, std::numeric_limits<real_t>::infinity()))
    {
        best = std::min(best, n.distance);
    }
    // inside the world's rectangle, but inside a box the nearest point is p itself
    return best - world_.robot_radius();
}

real_t PotentialField::attractive_potential(const Point &p) const
{
    const auto &g = world_.goal();
    const real_t d = std::hypot(p[0] - g[0], p[1] - g[1]);
    if (d <= p_.d_star)
    {
        return 0.5 * p_.zeta * d * d;
    }
    return p_.d_star * p_.zeta * d - 0.5 * p_.zeta * p_.d_star * p_.d_star;
}

PotentialField::Point PotentialField::attractive_force(const Point &p) const
{
    const auto &g = world_.goal();
    const real_t dx = g[0] - p[0];
    const real_t dy = g[1] - p[1];
    const real_t d = std::hypot(dx, dy);
    if (d <= p_.d_star)
    {
        return {p_.zeta * dx, p_.zeta * dy};
    }
    return {p_.zeta * p_.d_star * dx / d, p_.zeta * p_.d_star * dy / d};
}

real_t PotentialField::repulsive_potential(const Point &p) const
{
    real_t u = 0.0;
    for (const auto &n : nearby_(p, p_.rho_0 + world_.robot_radius()))
    {
        const real_t rho = n.distance - world_.robot_radius();
        if (rho <= 0.0)
        {
            return std::numeric_limits<real_t>::infinity();
        }
        const real_t a = 1.0 / rho - 1.0 / p_.rho_0;
        u += 0.5 * p_.eta * a * a;
    }
    return u;
}

PotentialField::Point PotentialField::repulsive_force(const Point &p) const
{
    Point f{0.0, 0.0};
    for (const auto &n : nearby_(p, p_.rho_0 + world_.robot_radius()))
    {
        if (n.distance <= 0.0)
        {
            continue; // inside the obstacle: no direction to push in
        }
        const real_t rho = std::max(n.distance - world_.robot_radius(), MIN_CLEARANCE);
        // -grad of 0.5 eta (1/rho - 1/rho_0)^2, with grad rho the unit vector from c to p
        const real_t magnitude = p_.eta * (1.0 / rho - 1.0 / p_.rho_0) / (rho * rho);
        f[0] += magnitude * (p[0] - n.c[0]) / n.distance;
        f[1] += magnitude * (p[1] - n.c[1]) / n.distance;
    }
    return f;
}

PotentialField::Point PotentialField::force(const Point &p) const
{
    const auto a = attractive_force(p);
    const auto r = repulsive_force(p);
    return {a[0] + r[0], a[1] + r[1]};
}

PotentialField::Result PotentialField::plan(const Point &start)
{
    rng_.seed(p_.seed);
    std::uniform_real_distribution<real_t> angle(0.0, 2.0 * M_PI);

    const auto &goal = world_.goal();
    Result result{Status::MAX_STEPS, {start}, 0, 0, {}};
    Point x = start;
    Point window_start = x;
    uint_t in_window = 0;

    while (result.n_steps < p_.max_steps)
    {
        const real_t to_goal = std::hypot(goal[0] - x[0], goal[1] - x[1]);
        if (to_goal <= p_.goal_tolerance)
        {
            result.status = Status::REACHED;
            return result;
        }

        // one step down the field, never past the goal
        const auto f = force(x);
        const real_t norm = std::hypot(f[0], f[1]);
        bool stuck = norm < 1.0e-9;
        if (!stuck)
        {
            const real_t h = std::min(p_.step, to_goal);
            const Point next{x[0] + h * f[0] / norm, x[1] + h * f[1] / norm};
            if (clearance(next) > 0.0)
            {
                x = next;
                result.path.push_back(x);
            }
            ++result.n_steps;
            if (++in_window == p_.stuck_window)
            {
                stuck =
                    std::hypot(x[0] - window_start[0], x[1] - window_start[1]) < p_.stuck_distance;
                window_start = x;
                in_window = 0;
            }
        }
        if (!stuck)
        {
            continue;
        }

        // a local minimum: walk out of it at random, or give up
        uint_t visits = 0;
        for (const auto &m : result.minima)
        {
            if (std::hypot(x[0] - m[0], x[1] - m[1]) < p_.same_minimum)
            {
                ++visits;
            }
        }
        result.minima.push_back(x);
        if (result.n_escapes == p_.max_escapes)
        {
            result.status = Status::LOCAL_MINIMUM;
            return result;
        }
        ++result.n_escapes;
        const uint_t walk = p_.walk_steps << std::min<uint_t>(visits, 10);
        for (uint_t k = 0; k < walk && result.n_steps < p_.max_steps; ++k)
        {
            const real_t a = angle(rng_);
            const Point next{x[0] + p_.walk_step * std::cos(a), x[1] + p_.walk_step * std::sin(a)};
            ++result.n_steps;
            if (clearance(next) > 0.0)
            {
                x = next;
                result.path.push_back(x);
            }
        }
        window_start = x;
        in_window = 0;
    }
    return result;
}

std::vector<PotentialField::Point> PotentialField::remove_loops(const std::vector<Point> &path,
                                                                real_t cell)
{
    if (cell <= 0.0)
    {
        throw std::invalid_argument("PotentialField::remove_loops: cell must be positive");
    }
    const auto key = [cell](const Point &p)
    {
        const auto i = static_cast<std::int64_t>(std::floor(p[0] / cell));
        const auto j = static_cast<std::int64_t>(std::floor(p[1] / cell));
        return (i << 32) ^ (j & 0xffffffff);
    };

    // the kept points, and for each cell they occupy the index of the kept point in it
    std::vector<Point> kept;
    std::vector<std::int64_t> kept_keys;
    std::unordered_map<std::int64_t, std::size_t> where;
    for (const auto &p : path)
    {
        const auto k = key(p);
        const auto it = where.find(k);
        if (it != where.end())
        {
            // back in a cell already passed: drop the loop since then
            const std::size_t i = it->second;
            for (std::size_t j = i + 1; j < kept.size(); ++j)
            {
                where.erase(kept_keys[j]);
            }
            kept.resize(i + 1);
            kept_keys.resize(i + 1);
            continue;
        }
        where[k] = kept.size();
        kept.push_back(p);
        kept_keys.push_back(k);
    }
    // the path ends where it ended, even if that cell was passed before
    if (!path.empty() && (kept.back()[0] != path.back()[0] || kept.back()[1] != path.back()[1]))
    {
        kept.push_back(path.back());
    }
    return kept;
}

real_t PotentialField::length(const std::vector<Point> &path)
{
    real_t total = 0.0;
    for (std::size_t i = 1; i < path.size(); ++i)
    {
        total += std::hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1]);
    }
    return total;
}

} // namespace planning
} // namespace bitsim
