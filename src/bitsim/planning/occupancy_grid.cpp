#include "bitsim/planning/occupancy_grid.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace bitsim
{
namespace planning
{

namespace
{
mesh::QuadMesh make_mesh(uint_t n_cols, uint_t n_rows, real_t cell_size, real_t x0, real_t y0)
{
    if (n_cols == 0 || n_rows == 0 || !(cell_size > 0.0))
    {
        throw std::invalid_argument("OccupancyGrid needs cells, and a positive cell size");
    }
    return mesh::QuadMesh::rectangle(n_cols, n_rows, cell_size, cell_size, {x0, y0});
}
} // namespace

OccupancyGrid::OccupancyGrid(uint_t n_cols, uint_t n_rows, real_t cell_size, real_t x0, real_t y0)
    : mesh_(make_mesh(n_cols, n_rows, cell_size, x0, y0)), occupied_(mesh_, 0)
{
}

bool OccupancyGrid::in_bounds(const GridCell &c) const noexcept { return mesh_.in_bounds(c); }

bool OccupancyGrid::is_free(const GridCell &c) const noexcept
{
    return in_bounds(c) && occupied_[mesh_.root_element(c)] == 0;
}

void OccupancyGrid::set_occupied(const GridCell &c, bool occupied)
{
    if (!in_bounds(c))
    {
        throw std::out_of_range("OccupancyGrid: the cell is not in the grid");
    }
    occupied_[mesh_.root_element(c)] = occupied ? 1 : 0;
}

void OccupancyGrid::add_rectangle(real_t x_min, real_t y_min, real_t x_max, real_t y_max)
{
    for (uint_t e = 0; e < mesh_.n_elements(); ++e)
    {
        const auto p = mesh_.centre(e);
        if (p[0] >= x_min && p[0] <= x_max && p[1] >= y_min && p[1] <= y_max)
        {
            occupied_[e] = 1;
        }
    }
}

void OccupancyGrid::add_circle(real_t x, real_t y, real_t radius)
{
    for (uint_t e = 0; e < mesh_.n_elements(); ++e)
    {
        const auto p = mesh_.centre(e);
        if (std::hypot(p[0] - x, p[1] - y) <= radius)
        {
            occupied_[e] = 1;
        }
    }
}

GridCell OccupancyGrid::to_cell(real_t x, real_t y) const noexcept
{
    return mesh_.root_index({x, y});
}

OccupancyGrid::Point OccupancyGrid::to_world(const GridCell &c) const noexcept
{
    return mesh_.root_centre(c);
}

std::vector<GridCell> OccupancyGrid::neighbours(const GridCell &c, bool diagonal) const
{
    std::vector<GridCell> result;
    for (int_t dr = -1; dr <= 1; ++dr)
    {
        for (int_t dc = -1; dc <= 1; ++dc)
        {
            if (dr == 0 && dc == 0)
            {
                continue;
            }
            const bool is_diagonal = dr != 0 && dc != 0;
            if (is_diagonal && !diagonal)
            {
                continue;
            }
            const GridCell n{c.col + dc, c.row + dr};
            if (!is_free(n))
            {
                continue;
            }
            if (is_diagonal && (!is_free({c.col + dc, c.row}) || !is_free({c.col, c.row + dr})))
            {
                continue;
            }
            result.push_back(n);
        }
    }
    return result;
}

uint_t OccupancyGrid::n_occupied() const
{
    return static_cast<uint_t>(std::count(occupied_.begin(), occupied_.end(), std::uint8_t{1}));
}

} // namespace planning
} // namespace bitsim
