// bitsim.worlds: the worlds robots move, plan and sense in
#include "common.h"

#include "bitsim/worlds/box_world.h"

#include <vector>

namespace bitsim::python
{

void bind_worlds(py::module_ m)
{
    using bitsim::worlds::BoxWorld;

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
}

} // namespace bitsim::python
