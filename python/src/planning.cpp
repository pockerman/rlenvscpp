// bitsim.planning: grids, graph search, RRT and potential fields
#include "common.h"

#include "bitsim/bitsim_config.h"

#include "bitsim/planning/adaptive_occupancy_map.h"
#include "bitsim/planning/box_world.h"
#include "bitsim/planning/graph_search.h"
#include "bitsim/planning/grid_search.h"
#ifdef BITSIM_FEM
#include "bitsim/planning/harmonic_potential.h"
#endif
#include "bitsim/planning/mesh_search.h"
#include "bitsim/planning/occupancy_grid.h"
#include "bitsim/planning/potential_field.h"
#include "bitsim/planning/probability_grid.h"
#include "bitsim/planning/rrt.h"

#include <pybind11/functional.h>
#include <pybind11/numpy.h>
#include <pybind11/operators.h>

#include <optional>

namespace bitsim::python
{
namespace
{
using namespace bitsim::planning;

void bind_grids(py::module_ &m)
{
    // the cell type is bound in bitsim.mesh, as CellIndex
    m.attr("GridCell") = py::type::of<GridCell>();

    py::class_<OccupancyGrid>(m, "OccupancyGrid",
                              "A grid of free and occupied cells, the cell (0, 0) with its corner "
                              "at (x0, y0)")
        .def(py::init<uint_t, uint_t, real_t, real_t, real_t>(), py::arg("n_cols"),
             py::arg("n_rows"), py::arg("cell_size"), py::arg("x0") = 0.0, py::arg("y0") = 0.0)
        .def_property_readonly("n_cols", &OccupancyGrid::n_cols)
        .def_property_readonly("n_rows", &OccupancyGrid::n_rows)
        .def_property_readonly("cell_size", &OccupancyGrid::cell_size)
        .def("in_bounds", &OccupancyGrid::in_bounds, py::arg("cell"))
        .def("is_free", &OccupancyGrid::is_free, py::arg("cell"))
        .def("set_occupied", &OccupancyGrid::set_occupied, py::arg("cell"),
             py::arg("occupied") = true)
        .def("add_rectangle", &OccupancyGrid::add_rectangle, py::arg("x_min"), py::arg("y_min"),
             py::arg("x_max"), py::arg("y_max"))
        .def("add_circle", &OccupancyGrid::add_circle, py::arg("x"), py::arg("y"),
             py::arg("radius"))
        .def("to_cell", &OccupancyGrid::to_cell, py::arg("x"), py::arg("y"))
        .def("to_world", &OccupancyGrid::to_world, py::arg("cell"), "The centre of the cell")
        .def("neighbours", &OccupancyGrid::neighbours, py::arg("cell"), py::arg("diagonal") = true)
        .def_property_readonly("n_occupied", &OccupancyGrid::n_occupied)
        .def_property_readonly("mesh", &OccupancyGrid::mesh,
                               py::return_value_policy::reference_internal,
                               "The mesh the grid is on")
        .def("__copy__", [](const OccupancyGrid &g) { return OccupancyGrid(g); })
        .def(
            "__deepcopy__", [](const OccupancyGrid &g, py::dict) { return OccupancyGrid(g); },
            py::arg("memo"))
        .def(
            "to_array",
            [](const OccupancyGrid &g)
            {
                py::array_t<bool> a({g.n_rows(), g.n_cols()});
                auto r = a.mutable_unchecked<2>();
                for (uint_t row = 0; row < g.n_rows(); ++row)
                {
                    for (uint_t col = 0; col < g.n_cols(); ++col)
                    {
                        r(row, col) =
                            !g.is_free({static_cast<int_t>(col), static_cast<int_t>(row)});
                    }
                }
                return a;
            },
            "True where occupied, indexed [row, col]: row 0 is the lowest y");

    py::class_<ProbabilityGrid> pg(m, "ProbabilityGrid",
                                   "Occupancy probabilities, updated in log odds from beams");
    py::class_<ProbabilityGrid::Parameters>(pg, "Parameters")
        .def(py::init<>())
        .def_readwrite("p_hit", &ProbabilityGrid::Parameters::p_hit)
        .def_readwrite("p_miss", &ProbabilityGrid::Parameters::p_miss)
        .def_readwrite("p_min", &ProbabilityGrid::Parameters::p_min)
        .def_readwrite("p_max", &ProbabilityGrid::Parameters::p_max);
    pg.def(py::init<uint_t, uint_t, real_t, real_t, real_t, const ProbabilityGrid::Parameters &>(),
           py::arg("n_cols"), py::arg("n_rows"), py::arg("cell_size"), py::arg("x0") = 0.0,
           py::arg("y0") = 0.0, py::arg("parameters") = ProbabilityGrid::Parameters())
        .def_property_readonly("n_cols", &ProbabilityGrid::n_cols)
        .def_property_readonly("n_rows", &ProbabilityGrid::n_rows)
        .def_property_readonly("cell_size", &ProbabilityGrid::cell_size)
        .def("in_bounds", &ProbabilityGrid::in_bounds, py::arg("cell"))
        .def("to_cell", &ProbabilityGrid::to_cell, py::arg("x"), py::arg("y"))
        .def("to_world", &ProbabilityGrid::to_world, py::arg("cell"))
        .def("probability", &ProbabilityGrid::probability, py::arg("cell"))
        .def("is_known", &ProbabilityGrid::is_known, py::arg("cell"))
        .def_property_readonly("mesh", &ProbabilityGrid::mesh,
                               py::return_value_policy::reference_internal,
                               "The mesh the grid is on")
        .def("integrate_beam", &ProbabilityGrid::integrate_beam, py::arg("origin"),
             py::arg("endpoint"), py::arg("hit"))
        .def("integrate_scan", &ProbabilityGrid::integrate_scan, py::arg("pose"),
             py::arg("bearings"), py::arg("ranges"), py::arg("max_range"),
             "A scan from the pose (x, y, yaw): bearings in the robot frame, ranges of max_range "
             "or more are misses")
        .def("to_occupancy_grid", &ProbabilityGrid::to_occupancy_grid,
             py::arg("occupied_threshold") = 0.5, py::arg("unknown_is_occupied") = true)
        .def(
            "to_array",
            [](const ProbabilityGrid &g)
            {
                py::array_t<real_t> a({g.n_rows(), g.n_cols()});
                auto r = a.mutable_unchecked<2>();
                for (uint_t row = 0; row < g.n_rows(); ++row)
                {
                    for (uint_t col = 0; col < g.n_cols(); ++col)
                    {
                        r(row, col) =
                            g.probability({static_cast<int_t>(col), static_cast<int_t>(row)});
                    }
                }
                return a;
            },
            "The probabilities, indexed [row, col]");
}

void bind_search(py::module_ &m)
{
    py::class_<SearchResult<GridCell>>(m, "GridSearchResult")
        .def_readonly("found", &SearchResult<GridCell>::found)
        .def_readonly("path", &SearchResult<GridCell>::path)
        .def_readonly("cost", &SearchResult<GridCell>::cost)
        .def_readonly("n_expanded", &SearchResult<GridCell>::n_expanded);

    m.def("a_star_grid", &a_star_grid, py::arg("grid"), py::arg("start"), py::arg("goal"),
          py::arg("diagonal") = true, py::arg("weight") = 1.0,
          "A* on the grid; weight > 1 is weighted A*");
    m.def("bfs_grid", &bfs_grid, py::arg("grid"), py::arg("start"), py::arg("goal"),
          py::arg("diagonal") = true);
    m.def("theta_star_grid", &theta_star_grid, py::arg("grid"), py::arg("start"), py::arg("goal"),
          "Any-angle paths: Theta*");
    m.def("line_of_sight", &line_of_sight, py::arg("grid"), py::arg("a"), py::arg("b"));

    using Point = AdaptiveOccupancyMap::Point;
    py::class_<AdaptiveOccupancyMap>(m, "AdaptiveOccupancyMap",
                                     "Free and occupied space on a mesh refined only near the "
                                     "obstacles")
        .def(py::init<uint_t, uint_t, real_t, real_t, real_t, real_t>(), py::arg("n_cols"),
             py::arg("n_rows"), py::arg("root_size"), py::arg("min_size"), py::arg("x0") = 0.0,
             py::arg("y0") = 0.0)
        .def_property_readonly("mesh", &AdaptiveOccupancyMap::mesh,
                               py::return_value_policy::reference_internal)
        .def_property_readonly("min_size", &AdaptiveOccupancyMap::min_size)
        .def("add_rectangle", &AdaptiveOccupancyMap::add_rectangle, py::arg("x_min"),
             py::arg("y_min"), py::arg("x_max"), py::arg("y_max"))
        .def("add_circle", &AdaptiveOccupancyMap::add_circle, py::arg("x"), py::arg("y"),
             py::arg("radius"))
        .def("is_free", py::overload_cast<uint_t>(&AdaptiveOccupancyMap::is_free, py::const_),
             py::arg("element"), "Whether the element is free")
        .def("is_free",
             py::overload_cast<const Point &>(&AdaptiveOccupancyMap::is_free, py::const_),
             py::arg("point"), "Whether the point is in a free element")
        .def(
            "find_element",
            [](const AdaptiveOccupancyMap &map, const Point &p) -> std::optional<uint_t>
            {
                const uint_t id = map.find_element(p);
                return id == mesh::INVALID_ID ? std::nullopt : std::optional<uint_t>(id);
            },
            py::arg("point"), "The element that contains the point, or None outside the map")
        .def("neighbours", &AdaptiveOccupancyMap::neighbours, py::arg("element"),
             "The free elements across its sides")
        .def_property_readonly("n_occupied", &AdaptiveOccupancyMap::n_occupied)
        .def("line_of_sight", &AdaptiveOccupancyMap::line_of_sight, py::arg("a"), py::arg("b"));

    py::class_<MeshPath>(m, "MeshPath", "What a search on an AdaptiveOccupancyMap found")
        .def_readonly("found", &MeshPath::found)
        .def_readonly("elements", &MeshPath::elements)
        .def_readonly("points", &MeshPath::points, "The start, element centres and the goal")
        .def_readonly("length", &MeshPath::length)
        .def_readonly("n_expanded", &MeshPath::n_expanded);

    m.def("a_star_mesh", &a_star_mesh, py::arg("map"), py::arg("start"), py::arg("goal"),
          py::arg("weight") = 1.0, "A* across the sides of the free elements");
    m.def("bfs_mesh", &bfs_mesh, py::arg("map"), py::arg("start"), py::arg("goal"));
    m.def("theta_star_mesh", &theta_star_mesh, py::arg("map"), py::arg("start"), py::arg("goal"),
          "Any-angle paths on the mesh: Theta*");
}

void bind_continuous(py::module_ &m)
{
    py::class_<BoxWorld> world(m, "BoxWorld",
                               "A rectangle with box obstacles, a round robot, a start and a "
                               "goal");
    py::class_<BoxWorld::Box>(world, "Box")
        .def(py::init(
                 [](real_t x0, real_t y0, real_t x1, real_t y1) {
                     return BoxWorld::Box{x0, y0, x1, y1};
                 }),
             py::arg("x0"), py::arg("y0"), py::arg("x1"), py::arg("y1"))
        .def_readwrite("x0", &BoxWorld::Box::x0)
        .def_readwrite("y0", &BoxWorld::Box::y0)
        .def_readwrite("x1", &BoxWorld::Box::x1)
        .def_readwrite("y1", &BoxWorld::Box::y1);
    py::class_<BoxWorld::RayHit>(world, "RayHit")
        .def_readonly("hit", &BoxWorld::RayHit::hit)
        .def_readonly("distance", &BoxWorld::RayHit::distance);
    world
        .def(py::init<real_t, real_t, std::vector<BoxWorld::Box>, real_t, const BoxWorld::Point &,
                      const BoxWorld::Point &>(),
             py::arg("width"), py::arg("height"), py::arg("obstacles"), py::arg("robot_radius"),
             py::arg("start"), py::arg("goal"))
        .def_static("warehouse", &BoxWorld::warehouse)
        .def_property_readonly("width", &BoxWorld::width)
        .def_property_readonly("height", &BoxWorld::height)
        .def_property_readonly("robot_radius", &BoxWorld::robot_radius)
        .def_property_readonly("obstacles", &BoxWorld::obstacles)
        .def_property_readonly("start", &BoxWorld::start)
        .def_property_readonly("goal", &BoxWorld::goal)
        .def("is_free", py::overload_cast<const BoxWorld::Point &>(&BoxWorld::is_free, py::const_),
             py::arg("p"))
        .def("is_free",
             py::overload_cast<const BoxWorld::Point &, real_t>(&BoxWorld::is_free, py::const_),
             py::arg("p"), py::arg("radius"))
        .def("occupancy_grid",
             py::overload_cast<real_t, real_t>(&BoxWorld::occupancy_grid, py::const_),
             py::arg("cell_size"), py::arg("margin"))
        .def("occupancy_grid", py::overload_cast<real_t>(&BoxWorld::occupancy_grid, py::const_),
             py::arg("cell_size"), "Obstacles grown by the robot's radius")
        .def("adaptive_map",
             py::overload_cast<real_t, real_t, real_t>(&BoxWorld::adaptive_map, py::const_),
             py::arg("root_size"), py::arg("min_size"), py::arg("margin"))
        .def("adaptive_map", py::overload_cast<real_t, real_t>(&BoxWorld::adaptive_map, py::const_),
             py::arg("root_size"), py::arg("min_size"), "Obstacles grown by the robot's radius")
        .def("ray_cast", &BoxWorld::ray_cast, py::arg("origin"), py::arg("angle"),
             py::arg("max_range"));

    py::class_<RRT> rrt(m, "RRT", "Rapidly-exploring random tree in a rectangle");
    py::class_<RRT::Parameters>(rrt, "Parameters")
        .def(py::init<>())
        .def_readwrite("step", &RRT::Parameters::step)
        .def_readwrite("goal_bias", &RRT::Parameters::goal_bias)
        .def_readwrite("goal_radius", &RRT::Parameters::goal_radius)
        .def_readwrite("max_iterations", &RRT::Parameters::max_iterations)
        .def_readwrite("collision_step", &RRT::Parameters::collision_step);
    py::class_<RRT::Node>(rrt, "Node")
        .def_readonly("p", &RRT::Node::p)
        .def_readonly("parent", &RRT::Node::parent);
    rrt.def(py::init<const RRT::Point &, const RRT::Point &, RRT::FreeTest, const RRT::Parameters &,
                     uint_t>(),
            py::arg("lower"), py::arg("upper"), py::arg("is_free"),
            py::arg("parameters") = RRT::Parameters(), py::arg("seed") = 42,
            "is_free(point) -> bool says whether the robot fits at a point")
        .def("plan", &RRT::plan, py::arg("start"), py::arg("goal"))
        .def_property_readonly("tree", &RRT::tree)
        .def("path", &RRT::path)
        .def_property_readonly("n_iterations", &RRT::n_iterations)
        .def("is_segment_free", &RRT::is_segment_free, py::arg("a"), py::arg("b"))
        .def("shortcut", &RRT::shortcut, py::arg("path"))
        .def_static("length", &RRT::length, py::arg("path"));

    py::class_<PotentialField> pf(m, "PotentialField",
                                  "Gradient descent on attractive and repulsive potentials, with "
                                  "random walks out of local minima");
    py::class_<PotentialField::Parameters>(pf, "Parameters")
        .def(py::init<>())
        .def_readwrite("zeta", &PotentialField::Parameters::zeta)
        .def_readwrite("d_star", &PotentialField::Parameters::d_star)
        .def_readwrite("eta", &PotentialField::Parameters::eta)
        .def_readwrite("rho_0", &PotentialField::Parameters::rho_0)
        .def_readwrite("step", &PotentialField::Parameters::step)
        .def_readwrite("goal_tolerance", &PotentialField::Parameters::goal_tolerance)
        .def_readwrite("max_steps", &PotentialField::Parameters::max_steps)
        .def_readwrite("stuck_window", &PotentialField::Parameters::stuck_window)
        .def_readwrite("stuck_distance", &PotentialField::Parameters::stuck_distance)
        .def_readwrite("max_escapes", &PotentialField::Parameters::max_escapes)
        .def_readwrite("walk_steps", &PotentialField::Parameters::walk_steps)
        .def_readwrite("walk_step", &PotentialField::Parameters::walk_step)
        .def_readwrite("same_minimum", &PotentialField::Parameters::same_minimum)
        .def_readwrite("seed", &PotentialField::Parameters::seed);
    py::enum_<PotentialField::Status>(pf, "Status")
        .value("REACHED", PotentialField::Status::REACHED)
        .value("LOCAL_MINIMUM", PotentialField::Status::LOCAL_MINIMUM)
        .value("MAX_STEPS", PotentialField::Status::MAX_STEPS);
    py::class_<PotentialField::Result>(pf, "Result")
        .def_readonly("status", &PotentialField::Result::status)
        .def_readonly("path", &PotentialField::Result::path)
        .def_readonly("n_steps", &PotentialField::Result::n_steps)
        .def_readonly("n_escapes", &PotentialField::Result::n_escapes)
        .def_readonly("minima", &PotentialField::Result::minima);
    pf.def(py::init<const BoxWorld &, const PotentialField::Parameters &>(), py::arg("world"),
           py::arg("parameters") = PotentialField::Parameters())
        .def("attractive_potential", &PotentialField::attractive_potential, py::arg("p"))
        .def("repulsive_potential", &PotentialField::repulsive_potential, py::arg("p"))
        .def("potential", &PotentialField::potential, py::arg("p"))
        .def("attractive_force", &PotentialField::attractive_force, py::arg("p"))
        .def("repulsive_force", &PotentialField::repulsive_force, py::arg("p"))
        .def("force", &PotentialField::force, py::arg("p"))
        .def("clearance", &PotentialField::clearance, py::arg("p"))
        .def("plan", py::overload_cast<const PotentialField::Point &>(&PotentialField::plan),
             py::arg("start"))
        .def("plan", py::overload_cast<>(&PotentialField::plan), "From the world's start")
        .def_property_readonly("parameters", &PotentialField::parameters)
        .def_property_readonly("world", &PotentialField::world)
        .def_static("remove_loops", &PotentialField::remove_loops, py::arg("path"), py::arg("cell"))
        .def_static("length", &PotentialField::length, py::arg("path"));
}

#ifdef BITSIM_FEM
// Built with the finite elements only, ENABLE_FEM
void bind_harmonic(py::module_ &m)
{
    using Point = HarmonicPotential::Point;
    py::class_<HarmonicPotential> harmonic(
        m, "HarmonicPotential",
        "A potential with no local minima, from Laplace's equation on an AdaptiveOccupancyMap, "
        "and a planner that rolls down it from a start to a goal");
    py::enum_<HarmonicPotential::Obstacles>(harmonic, "Obstacles")
        .value("INSULATED", HarmonicPotential::Obstacles::INSULATED)
        .value("HELD", HarmonicPotential::Obstacles::HELD);
    py::enum_<HarmonicPotential::Status>(harmonic, "Status")
        .value("REACHED", HarmonicPotential::Status::REACHED)
        .value("STUCK", HarmonicPotential::Status::STUCK)
        .value("MAX_STEPS", HarmonicPotential::Status::MAX_STEPS)
        .value("NOT_FREE", HarmonicPotential::Status::NOT_FREE);
    py::class_<HarmonicPotential::Parameters>(harmonic, "Parameters")
        .def(py::init<>())
        .def_readwrite("step_fraction", &HarmonicPotential::Parameters::step_fraction)
        .def_readwrite("goal_tolerance", &HarmonicPotential::Parameters::goal_tolerance)
        .def_readwrite("max_steps", &HarmonicPotential::Parameters::max_steps);
    py::class_<HarmonicPotential::Result>(harmonic, "Result")
        .def_readonly("status", &HarmonicPotential::Result::status)
        .def_readonly("path", &HarmonicPotential::Result::path)
        .def_readonly("length", &HarmonicPotential::Result::length)
        .def_readonly("n_steps", &HarmonicPotential::Result::n_steps);
    harmonic
        .def(py::init<const AdaptiveOccupancyMap &, const Point &, const Point &,
                      HarmonicPotential::Obstacles>(),
             py::arg("map"), py::arg("start"), py::arg("goal"),
             py::arg("obstacles") = HarmonicPotential::Obstacles::INSULATED, py::keep_alive<1, 2>())
        .def_property_readonly("start", &HarmonicPotential::start)
        .def_property_readonly("goal", &HarmonicPotential::goal)
        .def_property_readonly("obstacles", &HarmonicPotential::obstacles)
        .def("value", &HarmonicPotential::value, py::arg("point"))
        .def("gradient", &HarmonicPotential::gradient, py::arg("point"))
        .def_property_readonly(
            "values",
            [](const HarmonicPotential &h)
            {
                const auto &v = h.values();
                return py::array_t<real_t>(static_cast<py::ssize_t>(v.size()), v.values().data());
            },
            "The potential at each node of the map's mesh")
        .def("plan",
             py::overload_cast<const HarmonicPotential::Parameters &>(&HarmonicPotential::plan,
                                                                      py::const_),
             py::arg("parameters"))
        .def("plan", py::overload_cast<>(&HarmonicPotential::plan, py::const_));
}
#endif

} // namespace

void bind_planning(py::module_ m)
{
    bind_grids(m);
    bind_search(m);
    bind_continuous(m);
#ifdef BITSIM_FEM
    bind_harmonic(m);
#endif
}

} // namespace bitsim::python
