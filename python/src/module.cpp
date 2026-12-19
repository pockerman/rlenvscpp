// The Python module bitsim._bitsim. The package bitsim re-exports its submodules as
// bitsim.dynamics, bitsim.control and so on
#include "common.h"

#include "bitsim/bitsim_config.h"

PYBIND11_MODULE(_bitsim, m)
{
    namespace bp = bitsim::python;
    m.doc() = "pybind11 bindings of bitsim's core: dynamics, control, estimation, planning, "
              "worlds, trajectories and actuators";
    m.attr("__version__") = BITSIM_PYTHON_VERSION;

    bp::bind_dynamics(m.def_submodule("dynamics", "Motion models of robots and aircraft"));
    bp::bind_control(m.def_submodule("control", "Controllers: PID, LQR, MPC, flight control"));
    bp::bind_trajectory(m.def_submodule("trajectory", "Time scaling and track shapes"));
    bp::bind_geometry(m.def_submodule("geometry", "Rotation matrices and yaw, pitch and roll"));
    bp::bind_estimation(
        m.def_submodule("estimation", "State estimation: odometry, EKFs, EKF-SLAM"));
    // before planning, whose GridCell is the mesh's CellIndex
    bp::bind_mesh(m.def_submodule("mesh", "2D meshes of quadrilateral elements"));
#ifdef BITSIM_FEM
    bp::bind_fem(
        m.def_submodule("fem", "Finite elements on a mesh: the diffusion-reaction equation"));
#endif
    // before planning, whose potential field is over a BoxWorld
    bp::bind_worlds(m.def_submodule("worlds", "The worlds robots move, plan and sense in"));
    bp::bind_planning(m.def_submodule("planning", "Grids, graph search, RRT, potential fields"));
    bp::bind_sensors(
        m.def_submodule("sensors", "Simulated sensors: a magnetometer, a GPS receiver"));
    bp::bind_actuators(m.def_submodule("actuators", "DC and BLDC motors"));
    bp::bind_random(m.def_submodule(
        "random", "The C++ standard random generators, to draw what the C++ examples draw"));
}
