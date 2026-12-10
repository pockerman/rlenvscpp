#include "bitsim/planning/probability_grid.h"

#include "bitsim/mesh/supercover.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace bitsim
{
namespace planning
{

namespace
{
real_t to_log_odds(real_t p) { return std::log(p / (1.0 - p)); }

mesh::QuadMesh make_mesh(uint_t n_cols, uint_t n_rows, real_t cell_size, real_t x0, real_t y0)
{
    if (n_cols == 0 || n_rows == 0 || !(cell_size > 0.0))
    {
        throw std::invalid_argument("ProbabilityGrid needs cells, and a positive cell size");
    }
    return mesh::QuadMesh::rectangle(n_cols, n_rows, cell_size, cell_size, {x0, y0});
}
} // namespace

ProbabilityGrid::ProbabilityGrid(uint_t n_cols, uint_t n_rows, real_t cell_size, real_t x0,
                                 real_t y0)
    : ProbabilityGrid(n_cols, n_rows, cell_size, x0, y0, Parameters{})
{
}

ProbabilityGrid::ProbabilityGrid(uint_t n_cols, uint_t n_rows, real_t cell_size, real_t x0,
                                 real_t y0, const Parameters &parameters)
    : mesh_(make_mesh(n_cols, n_rows, cell_size, x0, y0)), l_hit_(to_log_odds(parameters.p_hit)),
      l_miss_(to_log_odds(parameters.p_miss)), l_min_(to_log_odds(parameters.p_min)),
      l_max_(to_log_odds(parameters.p_max)), log_odds_(mesh_, 0.0)
{
    if (!(parameters.p_hit > 0.5 && parameters.p_miss < 0.5 && parameters.p_min > 0.0 &&
          parameters.p_max < 1.0 && parameters.p_min < parameters.p_max))
    {
        throw std::invalid_argument("ProbabilityGrid: need 0 < p_min < p_miss < 0.5 < p_hit, "
                                    "p_max < 1");
    }
}

bool ProbabilityGrid::in_bounds(const GridCell &c) const noexcept { return mesh_.in_bounds(c); }

GridCell ProbabilityGrid::to_cell(real_t x, real_t y) const noexcept
{
    return mesh_.root_index({x, y});
}

ProbabilityGrid::Point ProbabilityGrid::to_world(const GridCell &c) const noexcept
{
    return mesh_.root_centre(c);
}

real_t ProbabilityGrid::probability(const GridCell &c) const noexcept
{
    if (!in_bounds(c))
    {
        return 0.5;
    }
    const real_t l = log_odds_[mesh_.root_element(c)];
    return 1.0 - 1.0 / (1.0 + std::exp(l));
}

bool ProbabilityGrid::is_known(const GridCell &c) const noexcept
{
    return in_bounds(c) && log_odds_[mesh_.root_element(c)] != 0.0;
}

void ProbabilityGrid::update_(const GridCell &c, real_t delta_log_odds)
{
    if (!in_bounds(c))
    {
        return;
    }
    real_t &l = log_odds_[mesh_.root_element(c)];
    l = std::clamp(l + delta_log_odds, l_min_, l_max_);
}

void ProbabilityGrid::integrate_beam(const Point &origin, const Point &endpoint, bool hit)
{
    const GridCell a = to_cell(origin[0], origin[1]);
    const GridCell b = to_cell(endpoint[0], endpoint[1]);

    // walk every cell the beam passes through, from a to b: the cells along the beam are made
    // more likely free, and the final cell more likely occupied only if the beam hit
    mesh::supercover(a, b,
                     [&](const GridCell &c)
                     {
                         update_(c, c == b && hit ? l_hit_ : l_miss_);
                         return true;
                     });
}

void ProbabilityGrid::integrate_scan(const std::array<real_t, 3> &pose,
                                     const std::vector<real_t> &bearings,
                                     const std::vector<real_t> &ranges, real_t max_range)
{
    const Point origin{pose[0], pose[1]};
    const std::size_t n = std::min(bearings.size(), ranges.size());
    for (std::size_t i = 0; i < n; ++i)
    {
        const real_t range = ranges[i];
        const bool hit = std::isfinite(range) && range < max_range;
        const real_t reach = hit ? range : max_range;
        const real_t angle = pose[2] + bearings[i];
        const Point endpoint{origin[0] + reach * std::cos(angle),
                             origin[1] + reach * std::sin(angle)};
        integrate_beam(origin, endpoint, hit);
    }
}

OccupancyGrid ProbabilityGrid::to_occupancy_grid(real_t occupied_threshold,
                                                 bool unknown_is_occupied) const
{
    OccupancyGrid grid(n_cols(), n_rows(), cell_size(), mesh_.origin()[0], mesh_.origin()[1]);
    for (uint_t row = 0; row < n_rows(); ++row)
    {
        for (uint_t col = 0; col < n_cols(); ++col)
        {
            const GridCell c{static_cast<int_t>(col), static_cast<int_t>(row)};
            const bool occupied =
                is_known(c) ? probability(c) >= occupied_threshold : unknown_is_occupied;
            if (occupied)
            {
                grid.set_occupied(c);
            }
        }
    }
    return grid;
}

} // namespace planning
} // namespace bitsim
