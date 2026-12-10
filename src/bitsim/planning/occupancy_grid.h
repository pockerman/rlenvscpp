#ifndef BITSIM_PLANNING_OCCUPANCY_GRID_H
#define BITSIM_PLANNING_OCCUPANCY_GRID_H

#include "bitsim/bitsim_types.h"
#include "bitsim/mesh/element_field.h"
#include "bitsim/mesh/quad_mesh.h"

#include <array>
#include <cstdint>
#include <vector>

namespace bitsim
{
namespace planning
{

///
/// @ingroup bitsim_planning
/// @brief A cell of an OccupancyGrid: its column, along x, and row, along y. It is the
/// mesh::CellIndex of the grid's element
///
using GridCell = mesh::CellIndex;

/**
 * @class OccupancyGrid
 * @ingroup bitsim_planning
 * @brief A rectangle of the plane cut into square cells, each free or occupied.
 *
 * Cell (0, 0) has its lower left corner at the origin given to the constructor; columns grow
 * with x and rows with y. Obstacles are added as rectangles and circles: every cell whose
 * centre is inside one is occupied. To keep a robot of radius r clear of the obstacles, grow
 * them by r when adding them.
 *
 * The grid is a uniform mesh::QuadMesh of square elements, cell (col, row) being its root
 * element (col, row), with whether each element is occupied held in a mesh::ElementField.
 */
class OccupancyGrid
{
  public:
    using Point = mesh::Point; ///< x and y [m]

    ///
    /// @param n_cols The number of columns, along x
    /// @param n_rows The number of rows, along y
    /// @param cell_size The side of a cell [m]
    /// @param x0 The x of the lower left corner of the grid [m]
    /// @param y0 The y of the lower left corner of the grid [m]
    ///
    OccupancyGrid(uint_t n_cols, uint_t n_rows, real_t cell_size, real_t x0 = 0.0, real_t y0 = 0.0);

    uint_t n_cols() const noexcept { return mesh_.n_x(); }
    uint_t n_rows() const noexcept { return mesh_.n_y(); }
    real_t cell_size() const noexcept { return mesh_.h_x(); }

    ///
    /// @brief The mesh the grid is on: element mesh().root_element(c) is cell c
    ///
    const mesh::QuadMesh &mesh() const noexcept { return mesh_; }

    bool in_bounds(const GridCell &c) const noexcept;

    ///
    /// @brief True if the cell is in the grid and not occupied
    ///
    bool is_free(const GridCell &c) const noexcept;

    void set_occupied(const GridCell &c, bool occupied = true);

    ///
    /// @brief Occupy the cells whose centres are in the rectangle [x_min, x_max] x [y_min, y_max]
    ///
    void add_rectangle(real_t x_min, real_t y_min, real_t x_max, real_t y_max);

    ///
    /// @brief Occupy the cells whose centres are within radius of (x, y)
    ///
    void add_circle(real_t x, real_t y, real_t radius);

    ///
    /// @brief The cell that the point (x, y) is in. It may be out of bounds
    ///
    GridCell to_cell(real_t x, real_t y) const noexcept;

    ///
    /// @brief The centre of a cell [m]
    ///
    Point to_world(const GridCell &c) const noexcept;

    ///
    /// @brief The free cells next to c: the four that share a side, and with diagonal the four
    /// that share a corner as well. A diagonal move is left out when either cell it passes
    /// between is occupied, so a path never cuts the corner of an obstacle
    ///
    std::vector<GridCell> neighbours(const GridCell &c, bool diagonal = true) const;

    ///
    /// @brief The number of occupied cells
    ///
    uint_t n_occupied() const;

  private:
    mesh::QuadMesh mesh_;
    // 1 where occupied; a byte, not std::vector<bool>, so a cell is a plain reference
    mesh::ElementField<std::uint8_t> occupied_;
};

} // namespace planning
} // namespace bitsim

#endif // BITSIM_PLANNING_OCCUPANCY_GRID_H
