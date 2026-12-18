// bitsim.dynamics: the motion models
#include "common.h"

#include "bitsim/dynamics/bicycle_kinematics.h"
#include "bitsim/dynamics/cart_pole_dynamics.h"
#include "bitsim/dynamics/diff_drive_kinematics.h"
#include "bitsim/dynamics/fixed_wing_dynamics.h"
#include "bitsim/dynamics/fixed_wing_trim.h"
#include "bitsim/dynamics/planar_quadrotor_dynamics.h"
#include "bitsim/dynamics/quadrotor_dynamics.h"

#include <array>
#include <optional>

namespace bitsim::python
{
namespace
{
using namespace bitsim::dynamics;

const std::array<std::string, 12> QUADROTOR_STATE = {"x", "y", "z", "u",   "v",     "w",
                                                     "p", "q", "r", "phi", "theta", "psi"};
const std::array<std::string, 3> PLANAR_STATE = {"X", "Y", "Theta"};

/// The rotor speeds as a row vector, from any sequence of 4 numbers
RealVec rotor_vector(const std::vector<real_t> &w)
{
    if (w.size() != 4)
    {
        throw py::value_error("a quadrotor has 4 rotors, not " + std::to_string(w.size()));
    }
    RealVec v(4);
    for (index_t i = 0; i < 4; ++i)
    {
        v[i] = w[static_cast<std::size_t>(i)];
    }
    return v;
}

void bind_quadrotor(py::module_ &m)
{
    py::enum_<QuadrotorLayout>(m, "QuadrotorLayout",
                               "PLUS: rotor 1 front, 2 right, 3 back, 4 left. X: PX4's numbering, "
                               "1 front-right, 2 rear-left, 3 front-left, 4 rear-right")
        .value("PLUS", QuadrotorLayout::PLUS)
        .value("X", QuadrotorLayout::X);

    py::class_<QuadrotorDynamicsConfig>(
        m, "QuadrotorDynamicsConfig",
        "The quadrotor: mass [kg], arm length l [m], thrust coefficient k_1 [N s^2] and drag "
        "torque coefficient k_2 [N m s^2] of the rotors, linear drag [N s/m], inertias Jx, Jy, Jz "
        "[kg m^2] and the time step dt [s]")
        .def(py::init(
                 [](real_t mass, real_t l, real_t k_1, real_t k_2, real_t Jx, real_t Jy, real_t Jz,
                    real_t dt, real_t drag, bool use_gravity, QuadrotorLayout layout)
                 {
                     QuadrotorDynamicsConfig c;
                     c.mass = mass;
                     c.l = l;
                     c.k_1 = k_1;
                     c.k_2 = k_2;
                     c.Jx = Jx;
                     c.Jy = Jy;
                     c.Jz = Jz;
                     c.dt = dt;
                     c.drag = drag;
                     c.use_gravity = use_gravity;
                     c.layout = layout;
                     return c;
                 }),
             py::kw_only(), py::arg("mass"), py::arg("l"), py::arg("k_1"), py::arg("k_2"),
             py::arg("Jx"), py::arg("Jy"), py::arg("Jz"), py::arg("dt"), py::arg("drag") = 0.0,
             py::arg("use_gravity") = true, py::arg("layout") = QuadrotorLayout::PLUS)
        .def_readwrite("mass", &QuadrotorDynamicsConfig::mass)
        .def_readwrite("l", &QuadrotorDynamicsConfig::l)
        .def_readwrite("k_1", &QuadrotorDynamicsConfig::k_1)
        .def_readwrite("k_2", &QuadrotorDynamicsConfig::k_2)
        .def_readwrite("drag", &QuadrotorDynamicsConfig::drag)
        .def_readwrite("dt", &QuadrotorDynamicsConfig::dt)
        .def_readwrite("Jx", &QuadrotorDynamicsConfig::Jx)
        .def_readwrite("Jy", &QuadrotorDynamicsConfig::Jy)
        .def_readwrite("Jz", &QuadrotorDynamicsConfig::Jz)
        .def_readwrite("use_gravity", &QuadrotorDynamicsConfig::use_gravity)
        .def_readwrite("layout", &QuadrotorDynamicsConfig::layout)
        .def("__repr__",
             [](const QuadrotorDynamicsConfig &c)
             {
                 return fields_repr<QuadrotorDynamicsConfig>(
                     "QuadrotorDynamicsConfig", c,
                     {{"mass", &QuadrotorDynamicsConfig::mass},
                      {"l", &QuadrotorDynamicsConfig::l},
                      {"k_1", &QuadrotorDynamicsConfig::k_1},
                      {"k_2", &QuadrotorDynamicsConfig::k_2},
                      {"Jx", &QuadrotorDynamicsConfig::Jx},
                      {"Jy", &QuadrotorDynamicsConfig::Jy},
                      {"Jz", &QuadrotorDynamicsConfig::Jz},
                      {"dt", &QuadrotorDynamicsConfig::dt},
                      {"drag", &QuadrotorDynamicsConfig::drag}});
             });

    m.def(
        "quadrotor_torques",
        [](const QuadrotorDynamicsConfig &config, const std::vector<real_t> &w)
        { return quadrotor_torques(config, rotor_vector(w)); },
        py::arg("config"), py::arg("rotor_speeds"),
        "Body torques [N m] about x, y, z (FRD) of the rotors at the speeds [rad/s]");

    py::class_<QuadrotorDynamics>(
        m, "QuadrotorDynamics",
        "Rigid-body quadrotor, PLUS or X layout, in NED with the body FRD: z points down. The "
        "state "
        "is x, y, z (world), u, v, w (body velocity), p, q, r (body rates), phi, theta, psi (Z-Y-X "
        "Euler angles)")
        .def(py::init(
                 [](const QuadrotorDynamicsConfig &config, const py::object &state)
                 {
                     auto s = state.is_none() ? to_state<12>(py::dict(), QUADROTOR_STATE)
                                              : to_state<12>(state, QUADROTOR_STATE);
                     return std::make_unique<QuadrotorDynamics>(config, s);
                 }),
             py::arg("config"), py::arg("state") = py::none(),
             "state: a dict of the state variables (missing ones are 0) or 12 values in the order "
             "x, y, z, u, v, w, p, q, r, phi, theta, psi")
        .def_property_readonly_static("state_names",
                                      [](const py::object &) { return QUADROTOR_STATE; })
        .def(
            "integrate",
            [](QuadrotorDynamics &self, const std::vector<real_t> &w)
            { self.integrate(rotor_vector(w)); },
            py::arg("rotor_speeds"), "One time step dt with the 4 rotor speeds [rad/s]")
        .def_property_readonly("state", [](const QuadrotorDynamics &self)
                               { return to_dict(self.get_state()); })
        .def_property_readonly("state_vector",
                               [](const QuadrotorDynamics &self)
                               {
                                   const auto v = self.get_state().get_values();
                                   return Eigen::Matrix<real_t, 12, 1>(v.data());
                               })
        .def("set_state", [](QuadrotorDynamics &self, const std::string &name, real_t value)
             { self.set_state_property(name, value); })
        .def_property_readonly("position", &QuadrotorDynamics::get_position)
        .def_property_readonly("velocity", &QuadrotorDynamics::get_velocity,
                               "Body-frame velocity u, v, w")
        .def_property_readonly("angular_velocity", &QuadrotorDynamics::get_angular_velocity,
                               "Body rates p, q, r")
        .def_property_readonly("euler_angles", &QuadrotorDynamics::get_euler_angles,
                               "phi, theta, psi")
        .def_property_readonly("phi", &QuadrotorDynamics::phi)
        .def_property_readonly("theta", &QuadrotorDynamics::theta)
        .def_property_readonly("psi", &QuadrotorDynamics::psi);

    py::class_<QuadrotorLinearModel>(
        m, "QuadrotorLinearModel",
        "dx/dt = A x + B u for the deviations from hover; A is 12 x 12 "
        "and B 12 x 4")
        .def_readonly("A", &QuadrotorLinearModel::A)
        .def_readonly("B", &QuadrotorLinearModel::B);
    m.def("quadrotor_hover_model", &quadrotor_hover_model, py::arg("config"), py::arg("yaw") = 0.0,
          "The quadrotor linearised about hover facing yaw [rad], in closed form. The state is in "
          "the order of QuadrotorDynamics.state_names, the input is the thrust [N] and the torques "
          "about x, y, z [N m]");
}

void bind_fixed_wing(py::module_ &m)
{
    auto fw_index = m.def_submodule("fw", "Where each variable is in a fixed-wing state");
    fw_index.attr("PN") = static_cast<int>(fw::PN);
    fw_index.attr("PE") = static_cast<int>(fw::PE);
    fw_index.attr("PD") = static_cast<int>(fw::PD);
    fw_index.attr("U") = static_cast<int>(fw::U);
    fw_index.attr("V") = static_cast<int>(fw::V);
    fw_index.attr("W") = static_cast<int>(fw::W);
    fw_index.attr("PHI") = static_cast<int>(fw::PHI);
    fw_index.attr("THETA") = static_cast<int>(fw::THETA);
    fw_index.attr("PSI") = static_cast<int>(fw::PSI);
    fw_index.attr("P") = static_cast<int>(fw::P);
    fw_index.attr("Q") = static_cast<int>(fw::Q);
    fw_index.attr("R") = static_cast<int>(fw::R);

    py::class_<FixedWingControls>(m, "FixedWingControls",
                                  "Surface deflections [rad], throttle 0..1 and brake 0..1")
        .def(py::init(
                 [](real_t elevator, real_t aileron, real_t rudder, real_t throttle, real_t brake) {
                     return FixedWingControls{elevator, aileron, rudder, throttle, brake};
                 }),
             py::arg("elevator") = 0.0, py::arg("aileron") = 0.0, py::arg("rudder") = 0.0,
             py::arg("throttle") = 0.0, py::arg("brake") = 0.0)
        .def_readwrite("elevator", &FixedWingControls::elevator)
        .def_readwrite("aileron", &FixedWingControls::aileron)
        .def_readwrite("rudder", &FixedWingControls::rudder)
        .def_readwrite("throttle", &FixedWingControls::throttle)
        .def_readwrite("brake", &FixedWingControls::brake)
        .def("__repr__",
             [](const FixedWingControls &c)
             {
                 return fields_repr<FixedWingControls>("FixedWingControls", c,
                                                       {{"elevator", &FixedWingControls::elevator},
                                                        {"aileron", &FixedWingControls::aileron},
                                                        {"rudder", &FixedWingControls::rudder},
                                                        {"throttle", &FixedWingControls::throttle},
                                                        {"brake", &FixedWingControls::brake}});
             });

    py::class_<LandingGearWheel>(m, "LandingGearWheel")
        .def(py::init<>())
        .def_readwrite("position", &LandingGearWheel::position, "body frame, FRD [m]")
        .def_readwrite("stiffness", &LandingGearWheel::stiffness)
        .def_readwrite("damping", &LandingGearWheel::damping)
        .def_readwrite("steers", &LandingGearWheel::steers)
        .def_readwrite("brakes", &LandingGearWheel::brakes);

    using P = FixedWingParameters;
    py::class_<P> params(m, "FixedWingParameters",
                         "Mass, inertia, geometry, stability derivatives, propeller and motor of "
                         "a fixed-wing aircraft. The defaults are the Aerosonde UAV of Beard and "
                         "McLain, Small Unmanned Aircraft");
    params.def(py::init<>())
        .def_static("aerosonde", &P::aerosonde)
        .def_property_readonly("aspect_ratio", &P::aspect_ratio);
#define BITSIM_FW_FIELD(name) params.def_readwrite(#name, &P::name)
    BITSIM_FW_FIELD(mass);
    BITSIM_FW_FIELD(Jx);
    BITSIM_FW_FIELD(Jy);
    BITSIM_FW_FIELD(Jz);
    BITSIM_FW_FIELD(Jxz);
    BITSIM_FW_FIELD(S);
    BITSIM_FW_FIELD(b);
    BITSIM_FW_FIELD(c);
    BITSIM_FW_FIELD(rho);
    BITSIM_FW_FIELD(e);
    BITSIM_FW_FIELD(CL0);
    BITSIM_FW_FIELD(CL_alpha);
    BITSIM_FW_FIELD(CL_q);
    BITSIM_FW_FIELD(CL_de);
    BITSIM_FW_FIELD(CD0);
    BITSIM_FW_FIELD(CD_q);
    BITSIM_FW_FIELD(CD_de);
    BITSIM_FW_FIELD(Cm0);
    BITSIM_FW_FIELD(Cm_alpha);
    BITSIM_FW_FIELD(Cm_q);
    BITSIM_FW_FIELD(Cm_de);
    BITSIM_FW_FIELD(stall_alpha);
    BITSIM_FW_FIELD(stall_sharpness);
    BITSIM_FW_FIELD(CY0);
    BITSIM_FW_FIELD(CY_beta);
    BITSIM_FW_FIELD(CY_p);
    BITSIM_FW_FIELD(CY_r);
    BITSIM_FW_FIELD(CY_da);
    BITSIM_FW_FIELD(CY_dr);
    BITSIM_FW_FIELD(Cl0);
    BITSIM_FW_FIELD(Cl_beta);
    BITSIM_FW_FIELD(Cl_p);
    BITSIM_FW_FIELD(Cl_r);
    BITSIM_FW_FIELD(Cl_da);
    BITSIM_FW_FIELD(Cl_dr);
    BITSIM_FW_FIELD(Cn0);
    BITSIM_FW_FIELD(Cn_beta);
    BITSIM_FW_FIELD(Cn_p);
    BITSIM_FW_FIELD(Cn_r);
    BITSIM_FW_FIELD(Cn_da);
    BITSIM_FW_FIELD(Cn_dr);
    BITSIM_FW_FIELD(prop_diameter);
    BITSIM_FW_FIELD(motor_KV);
    BITSIM_FW_FIELD(motor_R);
    BITSIM_FW_FIELD(motor_i0);
    BITSIM_FW_FIELD(battery_V);
    BITSIM_FW_FIELD(CT0);
    BITSIM_FW_FIELD(CT1);
    BITSIM_FW_FIELD(CT2);
    BITSIM_FW_FIELD(CQ0);
    BITSIM_FW_FIELD(CQ1);
    BITSIM_FW_FIELD(CQ2);
    BITSIM_FW_FIELD(max_elevator);
    BITSIM_FW_FIELD(max_aileron);
    BITSIM_FW_FIELD(max_rudder);
    BITSIM_FW_FIELD(max_throttle);
    BITSIM_FW_FIELD(gear);
    BITSIM_FW_FIELD(nose_steering);
    BITSIM_FW_FIELD(rolling_friction);
    BITSIM_FW_FIELD(brake_friction);
    BITSIM_FW_FIELD(side_friction);
#undef BITSIM_FW_FIELD

    py::class_<FixedWingForces>(m, "FixedWingForces",
                                "Body-frame force [N] and moment [N m], with the air data")
        .def_readonly("force", &FixedWingForces::force)
        .def_readonly("moment", &FixedWingForces::moment)
        .def_readonly("airspeed", &FixedWingForces::airspeed)
        .def_readonly("alpha", &FixedWingForces::alpha)
        .def_readonly("beta", &FixedWingForces::beta)
        .def_readonly("thrust", &FixedWingForces::thrust)
        .def_readonly("ground_load", &FixedWingForces::ground_load);

    py::class_<FixedWingDynamics>(
        m, "FixedWingDynamics",
        "6-DOF fixed-wing aircraft, NED world and FRD body frames. The state is pn, pe, pd, u, v, "
        "w, phi, theta, psi, p, q, r; bitsim.dynamics.fw names the indices")
        .def(py::init([](const FixedWingParameters &p, const Eigen::Matrix<real_t, 12, 1> &x)
                      { return std::make_unique<FixedWingDynamics>(p, FixedWingState(x)); }),
             py::arg("parameters"), py::arg("state"))
        .def("step", &FixedWingDynamics::step, py::arg("controls"), py::arg("dt"),
             "Advance dt seconds (RK4)")
        .def(
            "derivative",
            [](const FixedWingDynamics &self, const Eigen::Matrix<real_t, 12, 1> &x,
               const FixedWingControls &c)
            { return Eigen::Matrix<real_t, 12, 1>(self.derivative(FixedWingState(x), c)); },
            py::arg("state"), py::arg("controls"))
        .def(
            "forces",
            [](const FixedWingDynamics &self, const Eigen::Matrix<real_t, 12, 1> &x,
               const FixedWingControls &c) { return self.forces(FixedWingState(x), c); },
            py::arg("state"), py::arg("controls"))
        .def("limit", &FixedWingDynamics::limit, py::arg("controls"),
             "The controls clamped to the aircraft's limits")
        .def_property(
            "state",
            [](const FixedWingDynamics &self)
            { return Eigen::Matrix<real_t, 12, 1>(self.state()); },
            [](FixedWingDynamics &self, const Eigen::Matrix<real_t, 12, 1> &x)
            { self.state() = FixedWingState(x); })
        .def_property(
            "wind", [](const FixedWingDynamics &self) { return RealColVec3d(self.wind()); },
            &FixedWingDynamics::set_wind, "Steady wind, NED [m/s]")
        .def_property_readonly("parameters", &FixedWingDynamics::parameters)
        .def_property_readonly("time", &FixedWingDynamics::time)
        .def_property_readonly("airspeed", &FixedWingDynamics::airspeed)
        .def_property_readonly("alpha", &FixedWingDynamics::alpha)
        .def_property_readonly("beta", &FixedWingDynamics::beta)
        .def_property_readonly("altitude", &FixedWingDynamics::altitude)
        .def_property_readonly("ground_speed", &FixedWingDynamics::ground_speed)
        .def_property_readonly("course", &FixedWingDynamics::course)
        .def_property_readonly("climb_rate", &FixedWingDynamics::climb_rate)
        .def_property_readonly("on_ground", &FixedWingDynamics::on_ground)
        .def_static("rotation", &FixedWingDynamics::rotation, py::arg("phi"), py::arg("theta"),
                    py::arg("psi"), "Body to NED rotation matrix from the Euler angles");

    py::class_<FixedWingTrim>(m, "FixedWingTrim")
        .def_property_readonly("state", [](const FixedWingTrim &t)
                               { return Eigen::Matrix<real_t, 12, 1>(t.state); })
        .def_readonly("controls", &FixedWingTrim::controls)
        .def_readonly("airspeed", &FixedWingTrim::airspeed)
        .def_readonly("alpha", &FixedWingTrim::alpha)
        .def_readonly("beta", &FixedWingTrim::beta)
        .def_readonly("residual", &FixedWingTrim::residual)
        .def_readonly("converged", &FixedWingTrim::converged);

    m.def("trim_level_flight", &trim_level_flight, py::arg("parameters"), py::arg("airspeed"),
          py::arg("altitude") = 100.0, py::arg("heading") = 0.0,
          "Wings-level, constant-altitude trim at the airspeed [m/s]");

    py::class_<FixedWingLinearModel>(m, "FixedWingLinearModel",
                                     "x_dot = A x + B u about a trim; u = elevator, aileron, "
                                     "rudder, throttle")
        .def_property_readonly("A", [](const FixedWingLinearModel &l)
                               { return Eigen::Matrix<real_t, 12, 12>(l.A); })
        .def_property_readonly("B", [](const FixedWingLinearModel &l)
                               { return Eigen::Matrix<real_t, 12, 4>(l.B); });

    m.def("linearise", &linearise, py::arg("parameters"), py::arg("trim"));

    py::class_<FlightMode>(m, "FlightMode")
        .def_readonly("name", &FlightMode::name)
        .def_readonly("eigenvalue", &FlightMode::eigenvalue)
        .def_readonly("natural_frequency", &FlightMode::natural_frequency)
        .def_readonly("damping", &FlightMode::damping)
        .def_readonly("period", &FlightMode::period)
        .def_readonly("time_constant", &FlightMode::time_constant)
        .def("__repr__",
             [](const FlightMode &f)
             {
                 std::ostringstream out;
                 out << "FlightMode(" << f.name << ", eigenvalue=" << f.eigenvalue.real()
                     << (f.eigenvalue.imag() < 0 ? "" : "+") << f.eigenvalue.imag() << "j)";
                 return out.str();
             });

    m.def("flight_modes", &flight_modes, py::arg("model"),
          "Short period, phugoid, roll, Dutch roll and spiral from a linear model");
}

void bind_cart_pole(py::module_ &m)
{
    py::class_<CartPoleParameters>(m, "CartPoleParameters")
        .def(py::init(
                 [](real_t cart_mass, real_t pole_mass, real_t pole_half_length, real_t gravity,
                    real_t max_force, real_t track_half_length)
                 {
                     return CartPoleParameters{cart_mass, pole_mass, pole_half_length,
                                               gravity,   max_force, track_half_length};
                 }),
             py::arg("cart_mass") = 1.0, py::arg("pole_mass") = 0.1,
             py::arg("pole_half_length") = 0.5, py::arg("gravity") = 9.8,
             py::arg("max_force") = 10.0, py::arg("track_half_length") = 2.4)
        .def_readwrite("cart_mass", &CartPoleParameters::cart_mass)
        .def_readwrite("pole_mass", &CartPoleParameters::pole_mass)
        .def_readwrite("pole_half_length", &CartPoleParameters::pole_half_length)
        .def_readwrite("gravity", &CartPoleParameters::gravity)
        .def_readwrite("max_force", &CartPoleParameters::max_force)
        .def_readwrite("track_half_length", &CartPoleParameters::track_half_length);

    py::class_<CartPoleLinearModel>(m, "CartPoleLinearModel")
        .def_readonly("A", &CartPoleLinearModel::A)
        .def_readonly("B", &CartPoleLinearModel::B);

    py::class_<CartPoleDynamics>(m, "CartPoleDynamics",
                                 "Cart-pole; the state is x, x_dot, theta, theta_dot with theta "
                                 "= 0 upright")
        .def(py::init<const CartPoleParameters &, const CartPoleState &>(),
             py::arg("parameters") = CartPoleParameters(),
             py::arg("state") = CartPoleState::Zero().eval())
        .def("step", &CartPoleDynamics::step, py::arg("force"), py::arg("dt"))
        .def("derivative", &CartPoleDynamics::derivative, py::arg("state"), py::arg("force"))
        .def("linearise", &CartPoleDynamics::linearise,
             py::arg("state") = CartPoleState::Zero().eval(), py::arg("force") = 0.0)
        .def("limit", &CartPoleDynamics::limit, py::arg("force"))
        .def("energy", &CartPoleDynamics::energy, py::arg("state"))
        .def("off_track", &CartPoleDynamics::off_track)
        .def_property(
            "state", [](const CartPoleDynamics &self) { return CartPoleState(self.state()); },
            [](CartPoleDynamics &self, const CartPoleState &x) { self.state() = x; })
        .def_property_readonly("parameters", &CartPoleDynamics::parameters)
        .def_property_readonly("time", &CartPoleDynamics::time);
}

void bind_planar_quadrotor(py::module_ &m)
{
    py::class_<PlanarQuadrotorLinearModel>(m, "PlanarQuadrotorLinearModel",
                                           "dx/dt = A x + B u for the deviations from hover")
        .def_readonly("A", &PlanarQuadrotorLinearModel::A)
        .def_readonly("B", &PlanarQuadrotorLinearModel::B);

    py::class_<PlanarQuadrotorDynamics>(
        m, "PlanarQuadrotorDynamics",
        "A quadrotor in the vertical plane east and down. The state is y, z, phi, y_dot, z_dot, "
        "phi_dot (NED, z down, in the world); the input is the thrust [N] and the roll torque "
        "[N m]. It uses the mass, Jx, the drag and use_gravity of the QuadrotorDynamicsConfig")
        .def(py::init<const QuadrotorDynamicsConfig &, const PlanarQuadrotorState &>(),
             py::arg("config"), py::arg("state") = PlanarQuadrotorState::Zero().eval())
        .def("step", &PlanarQuadrotorDynamics::step, py::arg("input"), py::arg("dt"),
             "Advance by dt [s] with the input held, by fourth order Runge-Kutta")
        .def("derivative", &PlanarQuadrotorDynamics::derivative, py::arg("state"), py::arg("input"))
        .def("hover_input", &PlanarQuadrotorDynamics::hover_input,
             "The thrust that carries the weight, and no torque")
        .def("hover_model", &PlanarQuadrotorDynamics::hover_model,
             "The model linearised about hover, in closed form")
        .def_property(
            "state",
            [](const PlanarQuadrotorDynamics &self) { return PlanarQuadrotorState(self.state()); },
            [](PlanarQuadrotorDynamics &self, const PlanarQuadrotorState &x) { self.state() = x; })
        .def_property_readonly("config", &PlanarQuadrotorDynamics::config)
        .def_property_readonly("time", &PlanarQuadrotorDynamics::time);

    m.def(
        "to_quadrotor_state",
        [](const PlanarQuadrotorState &x) { return to_dict(to_quadrotor_state(x)); },
        py::arg("state"),
        "The state of QuadrotorDynamics, as a dict, for a planar state: no pitch, yaw or motion "
        "north");
    m.def("to_planar_state", &to_planar_state, py::arg("quadrotor"),
          "The planar state of a QuadrotorDynamics: y, z, phi and their rates, in the world");
}

void bind_ground_vehicles(py::module_ &m)
{
    const auto planar_state = [](const py::object &state) {
        return state.is_none() ? DiffDriveKinematics::make_state()
                               : to_state<3>(state, PLANAR_STATE);
    };

    py::class_<DiffDriveKinematics>(
        m, "DiffDriveKinematics",
        "Kinematic differential-drive robot; the state is X, Y, Theta. step(v, w) drives an arc "
        "for dt with the speed [m/s] and the rate of turn [rad/s]; errors=(e_d, e_phi) are added "
        "to "
        "the distance and the turn")
        .def(py::init([planar_state](real_t dt, const py::object &state)
                      { return std::make_unique<DiffDriveKinematics>(dt, planar_state(state)); }),
             py::arg("dt") = 0.01, py::arg("state") = py::none())
        .def(
            "step",
            [](DiffDriveKinematics &self, real_t v, real_t w, std::optional<real_t> dt,
               const std::array<real_t, 2> &errors) {
                self.step({v, w, errors}, dt.value_or(self.dt()));
            },
            py::arg("v"), py::arg("w"), py::arg("dt") = py::none(),
            py::arg("errors") = std::array<real_t, 2>{0.0, 0.0},
            "One step of dt, the model's own if not given; it also sets the Jacobians F and L")
        .def("matrix", &DiffDriveKinematics::get_matrix, py::arg("name"),
             "F or L, the Jacobians of the last step")
        .def_static(
            "from_wheel_speeds",
            [](real_t w_right, real_t w_left, real_t r, real_t l)
            {
                const auto u = DiffDriveKinematics::from_wheel_speeds(w_right, w_left, r, l);
                return std::make_pair(u.v, u.w);
            },
            py::arg("w_right"), py::arg("w_left"), py::arg("r"), py::arg("l"),
            "(v, w) for the wheel speeds [rad/s], the wheel radius r and the distance between the "
            "wheels l [m]")
        .def_static(
            "to_wheel_speeds",
            [](real_t v, real_t w, real_t r, real_t l)
            {
                const auto wheels = DiffDriveKinematics::to_wheel_speeds(v, w, r, l);
                return std::make_pair(wheels.right, wheels.left);
            },
            py::arg("v"), py::arg("w"), py::arg("r"), py::arg("l"),
            "(w_right, w_left) [rad/s] for the speed v [m/s] and the rate of turn w [rad/s]")
        .def_property("dt", &DiffDriveKinematics::dt, &DiffDriveKinematics::set_dt)
        .def_property("x", &DiffDriveKinematics::x,
                      [](DiffDriveKinematics &self, real_t x) { self.state()[0] = x; })
        .def_property("y", &DiffDriveKinematics::y,
                      [](DiffDriveKinematics &self, real_t y) { self.state()[1] = y; })
        .def_property("theta", &DiffDriveKinematics::theta,
                      [](DiffDriveKinematics &self, real_t theta) { self.state()[2] = theta; })
        .def_property_readonly("velocity", &DiffDriveKinematics::velocity)
        .def_property_readonly("angular_velocity", &DiffDriveKinematics::angular_velocity)
        .def_property_readonly("time", &DiffDriveKinematics::time)
        .def_property_readonly("state", [](const DiffDriveKinematics &self)
                               { return to_dict(self.state()); });

    py::class_<BicycleKinematicsConfig>(m, "BicycleKinematicsConfig")
        .def(py::init(
                 [](real_t dt, real_t L) {
                     return BicycleKinematicsConfig{dt, L};
                 }),
             py::arg("dt"), py::arg("L"))
        .def_readwrite("dt", &BicycleKinematicsConfig::dt)
        .def_readwrite("L", &BicycleKinematicsConfig::L, "wheelbase [m]");

    py::class_<BicycleKinematics>(
        m, "BicycleKinematics",
        "Kinematic bicycle; the state is X, Y, Theta. step(v, delta) with the speed [m/s] and the "
        "steering angle [rad]; errors=(e_v, e_delta) are added to them")
        .def(py::init([planar_state](const BicycleKinematicsConfig &config, const py::object &state)
                      { return std::make_unique<BicycleKinematics>(config, planar_state(state)); }),
             py::arg("config"), py::arg("state") = py::none())
        .def(
            "step",
            [](BicycleKinematics &self, real_t v, real_t delta, std::optional<real_t> dt,
               const std::array<real_t, 2> &errors) {
                self.step({v, delta, errors}, dt.value_or(self.config().dt));
            },
            py::arg("v"), py::arg("delta"), py::arg("dt") = py::none(),
            py::arg("errors") = std::array<real_t, 2>{0.0, 0.0},
            "One step of dt, config.dt if not given; it also sets the Jacobians F and L")
        .def("matrix", &BicycleKinematics::get_matrix, py::arg("name"),
             "F or L, the Jacobians of the last step")
        .def_property_readonly("time", &BicycleKinematics::time)
        .def_property_readonly("state",
                               [](const BicycleKinematics &self) { return to_dict(self.state()); });
}

} // namespace

void bind_dynamics(py::module_ m)
{
    bind_quadrotor(m);
    bind_fixed_wing(m);
    bind_cart_pole(m);
    bind_planar_quadrotor(m);
    bind_ground_vehicles(m);
}

} // namespace bitsim::python
