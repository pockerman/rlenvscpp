#ifndef BITSIM_MESH_QUAD_MESH_H
#define BITSIM_MESH_QUAD_MESH_H

#include "bitsim/bitsim_types.h"
#include "bitsim/geometry/geom_point.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <unordered_map>
#include <vector>

namespace bitsim
{
namespace mesh
{

/// @ingroup bitsim_mesh
/// @brief A point of the plane, (x, y) [m]
using Point = geometry::GeomPoint<2>;

/// @ingroup bitsim_mesh
/// @brief The id of no node or element
inline constexpr uint_t INVALID_ID = std::numeric_limits<uint_t>::max();

///
/// @ingroup bitsim_mesh
/// @brief A cell of a structured array: its column, along x, and its row, along y. The
/// coordinates may be negative or past the end, for a cell outside the array
///
struct CellIndex
{
    int_t col{0};
    int_t row{0};

    bool operator==(const CellIndex &other) const noexcept
    {
        return col == other.col && row == other.row;
    }

    bool operator!=(const CellIndex &other) const noexcept { return !(*this == other); }
};

///
/// @ingroup bitsim_mesh
/// @brief The four sides of a quadrilateral element, which are parallel to the axes
///
enum class Side : uint_t
{
    X_MIN = 0, ///< the side at the smallest x
    X_MAX = 1, ///< the side at the largest x
    Y_MIN = 2, ///< the side at the smallest y
    Y_MAX = 3  ///< the side at the largest y
};

///
/// @ingroup bitsim_mesh
/// @brief A quadrilateral element of a QuadMesh
///
struct QuadElement
{
    /// The ids of its corner nodes, counter-clockwise from the corner at the smallest x and y
    std::array<uint_t, 4> nodes{INVALID_ID, INVALID_ID, INVALID_ID, INVALID_ID};

    /// The root element it is, or descends from by refinement
    CellIndex root;

    /// How many times its root was split to make it: 0 for a root
    uint_t level{0};

    ///
    /// Its column and row among all the elements the mesh would have if it were refined
    /// uniformly to its level: at level l the mesh is (n_x 2^l) by (n_y 2^l) elements. For a
    /// root, the same as root
    ///
    CellIndex cell;
};

///
/// @ingroup bitsim_mesh
/// @brief A node in the middle of a side of an element, where the two finer elements across
/// that side meet. A field that is continuous over the mesh takes the mean of its values at
/// the two ends of the side there
///
struct HangingNode
{
    uint_t node{INVALID_ID};                            ///< the hanging node
    std::array<uint_t, 2> ends{INVALID_ID, INVALID_ID}; ///< the nodes at the ends of the side
};

///
/// @ingroup bitsim_mesh
/// @brief How the elements of a mesh after an adaptation came from those before it, to carry
/// the values of an ElementField across: see ElementField::transfer
///
struct ElementMap
{
    /// How many elements the mesh had before
    uint_t n_old_elements{0};

    ///
    /// For each element after, the elements before that it came from: one, itself or the
    /// element it was split from, or the four, in z-order, that were joined to make it
    ///
    std::vector<std::vector<uint_t>> sources;
};

/// \cond
namespace detail
{
// An element of the quadtrees as its level and its cell at that level
struct TreeKey
{
    uint_t level{0};
    std::int64_t col{0};
    std::int64_t row{0};

    bool operator==(const TreeKey &other) const noexcept
    {
        return level == other.level && col == other.col && row == other.row;
    }
};

struct TreeKeyHash
{
    std::size_t operator()(const TreeKey &k) const noexcept
    {
        std::size_t h = std::hash<std::int64_t>()(k.col);
        h ^= std::hash<std::int64_t>()(k.row) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
        h ^= std::hash<uint_t>()(k.level) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
        return h;
    }
};
} // namespace detail
/// \endcond

/**
 * @class QuadMesh
 * @ingroup bitsim_mesh
 * @brief A rectangle of the plane cut into quadrilateral elements with axis-aligned sides, which
 * can be refined and coarsened locally.
 *
 * The rectangle is a structured array of n_x by n_y root elements, each h_x wide and h_y high.
 * Root (0, 0) has its lower left corner at the origin; columns grow with x and rows with y. Each
 * root is the root of a quadtree: refine() splits an element into four, and coarsen() joins the
 * four back into one, so the mesh can be finer where it needs to be, such as around obstacles.
 *
 * The mesh is kept 2:1 balanced: two elements that share a side differ by at most one level, so
 * a side has one element or two half-size elements across it. Where it has two, the node where
 * they meet is a hanging node (hanging_nodes()).
 *
 * The elements are the leaves of the quadtrees, numbered root by root, the roots row by row and
 * the leaves of a root in z-order. On a mesh that was never refined, element (col, row) has the
 * id row * n_x + col. The nodes are the corners of the elements, numbered row by row in y, then
 * in x: on a mesh that was never refined, node (i, j), for i in [0, n_x] and j in [0, n_y], has
 * the id j * (n_x + 1) + i. Every adaptation numbers the elements and the nodes afresh.
 */
class QuadMesh
{
  public:
    /// The deepest an element can be refined
    static constexpr uint_t MAX_LEVEL = 20;

    ///
    /// @brief A rectangle of n_x by n_y elements, each h_x by h_y, with its lower left corner at
    /// origin
    ///
    static QuadMesh rectangle(uint_t n_x, uint_t n_y, real_t h_x, real_t h_y,
                              const Point &origin = {0.0, 0.0});

    uint_t n_nodes() const noexcept { return static_cast<uint_t>(nodes_.size()); }
    uint_t n_elements() const noexcept { return static_cast<uint_t>(elements_.size()); }

    const Point &node(uint_t id) const { return nodes_.at(id); }
    const QuadElement &element(uint_t id) const { return elements_.at(id); }

    ///
    /// @brief The corners of an element at the smallest and at the largest x and y [m]
    ///
    std::array<Point, 2> bounds(uint_t id) const;

    ///
    /// @brief The centre of an element [m]
    ///
    Point centre(uint_t id) const;

    ///
    /// @brief The elements across one side of an element, in order of increasing x or y along
    /// the side: one, or two finer ones. Empty on the boundary of the mesh
    ///
    std::vector<uint_t> neighbours(uint_t id, Side side) const;

    ///
    /// @brief The element that contains the point, or INVALID_ID if the point is outside the
    /// mesh. An element contains its sides at the smallest x and y, and the elements on the
    /// boundary at the largest x or y also contain that side, so every point of the closed
    /// rectangle is in exactly one element
    ///
    uint_t find_element(const Point &p) const noexcept;

    /// @name Adaptation
    /// @{

    ///
    /// @brief Split each of the elements into four, and then as many more as it takes to keep
    /// the mesh 2:1 balanced. Throws std::out_of_range for an id that is not an element, and
    /// std::invalid_argument for an element at MAX_LEVEL
    /// @return How the new elements came from the old ones
    ///
    ElementMap refine(const std::vector<uint_t> &ids);

    ///
    /// @brief Join back into one element each four that were split from it, all four of which
    /// are listed, unless the joined element would break the 2:1 balance. An element is joined
    /// at most one level per call; the elements that cannot be joined stay as they are. Throws
    /// std::out_of_range for an id that is not an element
    /// @return How the new elements came from the old ones
    ///
    ElementMap coarsen(const std::vector<uint_t> &ids);

    ///
    /// @brief The nodes in the middle of a side of an element, where the two finer elements
    /// across that side meet
    ///
    const std::vector<HangingNode> &hanging_nodes() const noexcept { return hanging_nodes_; }

    /// The level of the finest element
    uint_t max_level() const noexcept { return max_level_; }

    ///
    /// @brief Whether every two elements that share a side differ by at most one level. Always
    /// true after refine() and coarsen(); for checking
    ///
    bool is_balanced() const;
    /// @}

    /// @name The structured array of root elements
    /// @{
    uint_t n_x() const noexcept { return n_x_; }
    uint_t n_y() const noexcept { return n_y_; }
    real_t h_x() const noexcept { return h_x_; }
    real_t h_y() const noexcept { return h_y_; }
    const Point &origin() const noexcept { return origin_; }

    /// Whether the root is in the array
    bool in_bounds(const CellIndex &root) const noexcept;

    ///
    /// @brief The root whose cell contains the point: the cell [x0, x0 + h_x) x [y0, y0 + h_y).
    /// It is outside the array when the point is outside the mesh, or on its sides at the
    /// largest x or y
    ///
    CellIndex root_index(const Point &p) const noexcept;

    ///
    /// @brief The centre of a root's cell [m], also for a root outside the array
    ///
    Point root_centre(const CellIndex &root) const noexcept;

    ///
    /// @brief The id of the element that is the root. Throws std::out_of_range for a root
    /// outside the array, and std::logic_error for a root that has been refined, which is no
    /// longer an element
    ///
    uint_t root_element(const CellIndex &root) const;
    /// @}

  private:
    using Key = detail::TreeKey;
    using LeafIds = std::unordered_map<Key, uint_t, detail::TreeKeyHash>;

    QuadMesh() = default;

    // number the leaves, make their nodes and find the hanging nodes
    void rebuild_(std::vector<Key> leaves);
    Key key_(uint_t id) const;
    uint_t id_of_(const Key &k) const noexcept;

    uint_t n_x_{0};
    uint_t n_y_{0};
    real_t h_x_{0.0};
    real_t h_y_{0.0};
    Point origin_{0.0, 0.0};
    uint_t max_level_{0};
    std::vector<Point> nodes_;
    std::vector<QuadElement> elements_;
    std::vector<HangingNode> hanging_nodes_;
    // the id of each leaf
    LeafIds leaf_ids_;
    // the element that is each root, indexed row * n_x + col: INVALID_ID for a refined root
    std::vector<uint_t> root_elements_;
};

} // namespace mesh
} // namespace bitsim

/// \cond
// So that a CellIndex can be the key of an std::unordered_map, as in a_star
template <> struct std::hash<bitsim::mesh::CellIndex>
{
    std::size_t operator()(const bitsim::mesh::CellIndex &c) const noexcept
    {
        return std::hash<long long>()((static_cast<long long>(c.col) << 32) ^
                                      static_cast<long long>(c.row & 0xffffffff));
    }
};
/// \endcond

#endif // BITSIM_MESH_QUAD_MESH_H
