#ifndef BITSIM_PLANNING_PROBABILITY_GRID_H
#define BITSIM_PLANNING_PROBABILITY_GRID_H

#include "bitsim/bitsim_types.h"
#include "bitsim/geometry/geom_point.h"
#include "bitsim/mesh/element_field.h"
#include "bitsim/mesh/quad_mesh.h"
#include "bitsim/planning/occupancy_grid.h"

#include <array>
#include <vector>

namespace bitsim
{
namespace planning
{

/**
 * @class ProbabilityGrid
 * @ingroup bitsim_planning
 * @brief An occupancy map built from range sensors, each cell holding the probability that it is
 * occupied.
 *
 * Where an OccupancyGrid says only free or occupied, a ProbabilityGrid accumulates evidence: a
 * robot drives through the world and a range sensor reports how far away the nearest obstacle is
 * along each beam. Every beam marks the cells it passes through as a little more likely free, and
 * the cell it ends on, if it struck something, as a little more likely occupied. A cell no beam
 * has touched stays unknown.
 *
 * The evidence is kept as log-odds, \f$l = \log\frac{p}{1-p}\f$, so an update is just an addition
 * and is clamped to a range, after which thresholding gives the OccupancyGrid a planner can
 * search. The cells follow the same convention as OccupancyGrid: column (0, 0) has its lower left
 * corner at (x0, y0), columns grow with x and rows with y. Like OccupancyGrid, it is a uniform
 * mesh::QuadMesh, with the log-odds of each element held in a mesh::ElementField.
 */
class ProbabilityGrid
{
  public:
    using Point = geometry::GeomPoint<2>;

    /// The inverse sensor model: how strongly one beam moves a cell's probability
    struct Parameters
    {
        real_t p_hit{0.7};  ///< a cell a beam ends on is this likely occupied
        real_t p_miss{0.4}; ///< a cell a beam passes through is this likely occupied (< 0.5)
        real_t p_min{0.12}; ///< the probability is clamped to [p_min, p_max]
        real_t p_max{0.97};
    };

    ///
    /// @param n_cols The number of columns, along x
    /// @param n_rows The number of rows, along y
    /// @param cell_size The side of a cell [m]
    /// @param x0 The x of the lower left corner of the grid [m]
    /// @param y0 The y of the lower left corner of the grid [m]
    ///
    ProbabilityGrid(uint_t n_cols, uint_t n_rows, real_t cell_size, real_t x0 = 0.0,
                    real_t y0 = 0.0);

    ///
    /// @brief As above, with the inverse sensor model given
    ///
    ProbabilityGrid(uint_t n_cols, uint_t n_rows, real_t cell_size, real_t x0, real_t y0,
                    const Parameters &parameters);

    uint_t n_cols() const noexcept { return mesh_.n_x(); }
    uint_t n_rows() const noexcept { return mesh_.n_y(); }
    real_t cell_size() const noexcept { return mesh_.h_x(); }

    ///
    /// @brief The mesh the grid is on: element mesh().root_element(c) is cell c
    ///
    const mesh::QuadMesh &mesh() const noexcept { return mesh_; }

    bool in_bounds(const GridCell &c) const noexcept;
    GridCell to_cell(real_t x, real_t y) const noexcept;
    Point to_world(const GridCell &c) const noexcept;

    ///
    /// @brief The probability that the cell is occupied, 0.5 for an unknown or out-of-bounds cell
    ///
    real_t probability(const GridCell &c) const noexcept;

    ///
    /// @brief Whether any beam has touched the cell. An untouched cell keeps the 0.5 prior
    ///
    bool is_known(const GridCell &c) const noexcept;

    ///
    /// @brief Fold one range beam into the map: the cells from origin to endpoint are made more
    /// likely free, and if hit the endpoint cell is made more likely occupied. origin and
    /// endpoint are in world metres; set hit false when the beam reached its maximum range
    /// without striking anything. Cells outside the grid are ignored, so a hit beyond the grid
    /// only frees the cells the beam crossed: make the grid a little larger than the walls it
    /// should capture
    ///
    void integrate_beam(const Point &origin, const Point &endpoint, bool hit);

    ///
    /// @brief Fold a whole scan taken at pose (x, y, heading): beam i is cast along
    /// heading + bearings[i] and measured ranges[i]. A range of max_range or more, or not finite,
    /// is treated as a miss
    ///
    void integrate_scan(const std::array<real_t, 3> &pose, const std::vector<real_t> &bearings,
                        const std::vector<real_t> &ranges, real_t max_range);

    ///
    /// @brief The map as an OccupancyGrid for a planner: a cell is occupied if its probability is
    /// at least occupied_threshold. An unknown cell, which no beam has seen, is occupied when
    /// unknown_is_occupied, the safe default, so a planner does not route through unseen space
    ///
    OccupancyGrid to_occupancy_grid(real_t occupied_threshold = 0.5,
                                    bool unknown_is_occupied = true) const;

  private:
    void update_(const GridCell &c, real_t delta_log_odds);

    mesh::QuadMesh mesh_;
    real_t l_hit_;
    real_t l_miss_;
    real_t l_min_;
    real_t l_max_;
    mesh::ElementField<real_t> log_odds_;
};

} // namespace planning
} // namespace bitsim

#endif // BITSIM_PLANNING_PROBABILITY_GRID_H
