// bitsim.control: the controllers
#include "common.h"

#include "bitsim/control/cmds/rc/rc_command.h"
#include "bitsim/control/fixed_wing_autopilot.h"
#include "bitsim/control/fixed_wing_mission.h"
#include "bitsim/control/linear_mpc.h"
#include "bitsim/control/lqr.h"
#include "bitsim/control/pid_controller.h"
#include "bitsim/control/quadrotor_flight_controller.h"

namespace bitsim::python
{
namespace
{
using namespace bitsim::control;
using cmds::RCCommand;
using dynamics::FixedWingDynamics;

/// A FixedWingMission refers to its autopilot: it is kept here, so that the Python object keeps
/// both alive
struct PyFixedWingMission
{
    FixedWingAutopilot autopilot;
    FixedWingMission mission;

    PyFixedWingMission(const FixedWingAutopilot &a, const Runway &runway,
                       const std::vector<MissionWaypoint> &route,
                       const FixedWingMissionSettings &settings)
        : autopilot(a), mission(autopilot, runway, route, settings)
    {
    }
    // a copy's mission would still refer to the autopilot of the original
    PyFixedWingMission(const PyFixedWingMission &) = delete;
    PyFixedWingMission &operator=(const PyFixedWingMission &) = delete;
};

void bind_pid_lqr_mpc(py::module_ &m)
{
    py::class_<PIDController>(m, "PIDController")
        .def(py::init<real_t, real_t, real_t>(), py::arg("Kp"), py::arg("Ki"), py::arg("Kd"))
        .def_property_readonly("kp", &PIDController::get_kp)
        .def_property_readonly("ki", &PIDController::get_ki)
        .def_property_readonly("kd", &PIDController::get_kd)
        .def_property_readonly("is_limited", &PIDController::is_limited)
        .def_property_readonly("integral", &PIDController::integral)
        .def(
            "set_control_limits",
            [](PIDController &self, real_t lower, real_t upper) {
                self.set_control_limits({lower, upper});
            },
            py::arg("lower"), py::arg("upper"),
            "Clamp the output, and stop integrating while it is clamped (anti-windup)")
        .def("compute_ctrl_signal", &PIDController::compute_ctrl_signal, py::arg("current"),
             py::arg("target"), py::arg("dt"), py::arg("feedforward") = 0.0)
        .def("__call__", &PIDController::compute_ctrl_signal, py::arg("current"), py::arg("target"),
             py::arg("dt"), py::arg("feedforward") = 0.0)
        .def("reset", &PIDController::reset);

    py::class_<DiscreteLinearModel>(m, "DiscreteLinearModel")
        .def_readonly("A", &DiscreteLinearModel::A)
        .def_readonly("B", &DiscreteLinearModel::B);
    m.def("discretise", &discretise, py::arg("A"), py::arg("B"), py::arg("dt"),
          "Zero-order-hold discretisation of x_dot = A x + B u");
    m.def("solve_dare", &solve_dare, py::arg("A"), py::arg("B"), py::arg("Q"), py::arg("R"),
          "The discrete algebraic Riccati equation");
    m.def("solve_care", &solve_care, py::arg("A"), py::arg("B"), py::arg("Q"), py::arg("R"),
          "The continuous algebraic Riccati equation");

    py::class_<LQRSolution>(m, "LQRSolution", "u = -K x, and the Riccati solution P")
        .def_readonly("K", &LQRSolution::K)
        .def_readonly("P", &LQRSolution::P)
        .def("__iter__", [](const LQRSolution &s) { return py::iter(py::make_tuple(s.K, s.P)); });
    m.def("dlqr", &dlqr, py::arg("A"), py::arg("B"), py::arg("Q"), py::arg("R"),
          "Discrete-time LQR: K, P = dlqr(A, B, Q, R)");
    m.def("lqr", &lqr, py::arg("A"), py::arg("B"), py::arg("Q"), py::arg("R"),
          "Continuous-time LQR: K, P = lqr(A, B, Q, R)");

    py::class_<LQRController>(m, "LQRController",
                              "u = u_ref - K (x - x_ref), clamped to the input bounds")
        .def(py::init<const RealMat &>(), py::arg("K"))
        .def("set_reference", &LQRController::set_reference, py::arg("x_ref"), py::arg("u_ref"))
        .def("set_input_bounds", &LQRController::set_input_bounds, py::arg("lower"),
             py::arg("upper"))
        .def("control", &LQRController::control, py::arg("x"))
        .def("__call__", &LQRController::control, py::arg("x"))
        .def_property_readonly("gain", &LQRController::gain)
        .def_property_readonly("state_reference", &LQRController::state_reference)
        .def_property_readonly("input_reference", &LQRController::input_reference)
        .def_property_readonly("n_states", &LQRController::n_states)
        .def_property_readonly("n_inputs", &LQRController::n_inputs);

    using maths::optimization::QPSettings;
    using maths::optimization::QPStatus;
    py::class_<QPSettings>(m, "QPSettings", "Settings of the ADMM QP solver behind LinearMPC")
        .def(py::init<>())
        .def_readwrite("rho", &QPSettings::rho)
        .def_readwrite("sigma", &QPSettings::sigma)
        .def_readwrite("alpha", &QPSettings::alpha)
        .def_readwrite("eps_abs", &QPSettings::eps_abs)
        .def_readwrite("eps_rel", &QPSettings::eps_rel)
        .def_readwrite("max_iterations", &QPSettings::max_iterations)
        .def_readwrite("check_every", &QPSettings::check_every)
        .def_readwrite("adaptive_rho", &QPSettings::adaptive_rho)
        .def_readwrite("scaling_iterations", &QPSettings::scaling_iterations);
    py::enum_<QPStatus>(m, "QPStatus")
        .value("SOLVED", QPStatus::SOLVED)
        .value("MAX_ITERATIONS", QPStatus::MAX_ITERATIONS)
        .value("NOT_SET_UP", QPStatus::NOT_SET_UP);

    using Matrix = RealMat;
    using Vector = RealColVec;
    py::class_<LinearMPC>(m, "LinearMPC",
                          "Linear MPC: min sum (x-x_ref)'Q(x-x_ref) + (u-u_ref)'R(u-u_ref) over "
                          "the horizon, with input bounds and soft state bounds")
        .def(py::init<uint_t, uint_t, uint_t, const QPSettings &>(), py::arg("n_states"),
             py::arg("n_inputs"), py::arg("horizon"), py::arg("settings") = QPSettings())
        .def("set_model", py::overload_cast<const Matrix &, const Matrix &>(&LinearMPC::set_model),
             py::arg("A"), py::arg("B"), "x[k+1] = A x[k] + B u[k]")
        .def("set_model",
             py::overload_cast<const std::vector<Matrix> &, const std::vector<Matrix> &,
                               const std::vector<Vector> &>(&LinearMPC::set_model),
             py::arg("A"), py::arg("B"), py::arg("c") = std::vector<Vector>{},
             "A time-varying model x[k+1] = A[k] x[k] + B[k] u[k] + c[k]")
        .def("set_weights",
             py::overload_cast<const Matrix &, const Matrix &>(&LinearMPC::set_weights),
             py::arg("Q"), py::arg("R"))
        .def("set_weights",
             py::overload_cast<const Matrix &, const Matrix &, const Matrix &>(
                 &LinearMPC::set_weights),
             py::arg("Q"), py::arg("R"), py::arg("P"))
        .def("set_input_bounds", &LinearMPC::set_input_bounds, py::arg("lower"), py::arg("upper"))
        .def("set_state_bounds", &LinearMPC::set_state_bounds, py::arg("lower"), py::arg("upper"),
             py::arg("penalty") = 0.0)
        .def("set_reference",
             py::overload_cast<const Vector &, const Vector &>(&LinearMPC::set_reference),
             py::arg("x_ref"), py::arg("u_ref"))
        .def("set_reference",
             py::overload_cast<const std::vector<Vector> &, const std::vector<Vector> &>(
                 &LinearMPC::set_reference),
             py::arg("x_ref"), py::arg("u_ref"))
        .def("solve", &LinearMPC::solve, py::arg("x0"), "The first input of the optimal plan")
        .def_property_readonly("predicted_states", &LinearMPC::predicted_states)
        .def_property_readonly("predicted_inputs", &LinearMPC::predicted_inputs)
        .def_property_readonly("status", &LinearMPC::status)
        .def_property_readonly("iterations", &LinearMPC::iterations)
        .def_property_readonly("horizon", &LinearMPC::horizon)
        .def_property_readonly("n_states", &LinearMPC::n_states)
        .def_property_readonly("n_inputs", &LinearMPC::n_inputs)
        .def_property_readonly("terminal_weight", &LinearMPC::terminal_weight);
}

void bind_quadrotor_control(py::module_ &m)
{
    py::class_<RCCommand>(m, "RCCommand",
                          "Sticks of an RC transmitter: throttle 0..1, yaw, pitch, roll -1..1")
        .def(py::init(
                 [](real_t throttle, real_t yaw, real_t pitch, real_t roll, bool armed) {
                     return RCCommand{throttle, yaw, pitch, roll, armed};
                 }),
             py::arg("throttle") = 0.0, py::arg("yaw") = 0.0, py::arg("pitch") = 0.0,
             py::arg("roll") = 0.0, py::arg("armed") = false)
        .def_readwrite("throttle", &RCCommand::throttle)
        .def_readwrite("yaw", &RCCommand::yaw)
        .def_readwrite("pitch", &RCCommand::pitch)
        .def_readwrite("roll", &RCCommand::roll)
        .def_readwrite("armed", &RCCommand::armed)
        .def("clamped", &RCCommand::clamped);

    m.def(
        "quadrotor_mixer",
        [](const dynamics::QuadrotorDynamicsConfig &config, real_t thrust, const RealColVec3d &tau,
           real_t max_rotor_speed)
        { return RealColVec(quadrotor_mixer(config, thrust, tau, max_rotor_speed).transpose()); },
        py::arg("config"), py::arg("thrust"), py::arg("torques"), py::arg("max_rotor_speed"),
        "The 4 rotor speeds [rad/s] that give the total thrust [N] and the body torques [N m], "
        "within 0..max_rotor_speed");

    py::class_<QuadrotorFlightController> fc(
        m, "QuadrotorFlightController",
        "Angle mode: the sticks set the tilt and the yaw rate, a PD loop on the attitude and the "
        "mixer give the rotor speeds");
    py::class_<QuadrotorFlightController::Parameters>(fc, "Parameters")
        .def(py::init<>())
        .def_readwrite("max_tilt", &QuadrotorFlightController::Parameters::max_tilt)
        .def_readwrite("max_yaw_rate", &QuadrotorFlightController::Parameters::max_yaw_rate)
        .def_readwrite("thrust_to_weight", &QuadrotorFlightController::Parameters::thrust_to_weight)
        .def_readwrite("attitude_frequency",
                       &QuadrotorFlightController::Parameters::attitude_frequency)
        .def_readwrite("attitude_damping", &QuadrotorFlightController::Parameters::attitude_damping)
        .def_readwrite("yaw_rate_gain", &QuadrotorFlightController::Parameters::yaw_rate_gain);
    fc.def(py::init<const dynamics::QuadrotorDynamicsConfig &,
                    const QuadrotorFlightController::Parameters &>(),
           py::arg("config"), py::arg("parameters") = QuadrotorFlightController::Parameters())
        .def(
            "rotor_speeds",
            [](const QuadrotorFlightController &self, const RCCommand &command,
               const dynamics::QuadrotorDynamics &quadrotor)
            { return RealColVec(self.rotor_speeds(command, quadrotor).transpose()); },
            py::arg("command"), py::arg("quadrotor"))
        .def_property_readonly("hover_throttle", &QuadrotorFlightController::hover_throttle)
        .def_property_readonly("max_rotor_speed", &QuadrotorFlightController::max_rotor_speed)
        .def_property_readonly("parameters", &QuadrotorFlightController::parameters);
}

void bind_fixed_wing_control(py::module_ &m)
{
    py::class_<FixedWingCommands>(m, "FixedWingCommands",
                                  "Airspeed [m/s], altitude [m] and course [rad] to hold")
        .def(py::init(
                 [](real_t airspeed, real_t altitude, real_t course) {
                     return FixedWingCommands{airspeed, altitude, course};
                 }),
             py::arg("airspeed") = 25.0, py::arg("altitude") = 100.0, py::arg("course") = 0.0)
        .def_readwrite("airspeed", &FixedWingCommands::airspeed)
        .def_readwrite("altitude", &FixedWingCommands::altitude)
        .def_readwrite("course", &FixedWingCommands::course);

    using G = FixedWingAutopilotGains;
    py::class_<G> gains(m, "FixedWingAutopilotGains");
    gains.def(py::init<>());
#define BITSIM_GAIN(name) gains.def_readwrite(#name, &G::name)
    BITSIM_GAIN(roll_kp);
    BITSIM_GAIN(roll_kd);
    BITSIM_GAIN(course_kp);
    BITSIM_GAIN(course_ki);
    BITSIM_GAIN(sideslip_kp);
    BITSIM_GAIN(sideslip_ki);
    BITSIM_GAIN(pitch_kp);
    BITSIM_GAIN(pitch_kd);
    BITSIM_GAIN(pitch_dc_gain);
    BITSIM_GAIN(altitude_kp);
    BITSIM_GAIN(altitude_ki);
    BITSIM_GAIN(throttle_kp);
    BITSIM_GAIN(throttle_ki);
    BITSIM_GAIN(airspeed_pitch_kp);
    BITSIM_GAIN(airspeed_pitch_ki);
#undef BITSIM_GAIN

    using D = FixedWingAutopilotDesign;
    py::class_<D> design(m, "FixedWingAutopilotDesign",
                         "What the gains are designed from: the trim airspeed, the bandwidth "
                         "separation of the loops, their damping and the limits");
    design.def(py::init<>());
#define BITSIM_DESIGN(name) design.def_readwrite(#name, &D::name)
    BITSIM_DESIGN(airspeed);
    BITSIM_DESIGN(roll_error_max);
    BITSIM_DESIGN(roll_damping);
    BITSIM_DESIGN(course_separation);
    BITSIM_DESIGN(course_damping);
    BITSIM_DESIGN(sideslip_error_max);
    BITSIM_DESIGN(sideslip_damping);
    BITSIM_DESIGN(pitch_error_max);
    BITSIM_DESIGN(pitch_damping);
    BITSIM_DESIGN(altitude_separation);
    BITSIM_DESIGN(altitude_damping);
    BITSIM_DESIGN(airspeed_frequency);
    BITSIM_DESIGN(airspeed_damping);
    BITSIM_DESIGN(airspeed_pitch_separation);
    BITSIM_DESIGN(airspeed_pitch_damping);
    BITSIM_DESIGN(max_bank);
    BITSIM_DESIGN(max_pitch);
    BITSIM_DESIGN(min_pitch);
    BITSIM_DESIGN(altitude_band);
#undef BITSIM_DESIGN

    py::class_<FixedWingAutopilot> ap(
        m, "FixedWingAutopilot",
        "Successive loop closure (Beard and McLain, ch. 6): roll and course, pitch and altitude, "
        "airspeed with throttle or pitch, by an altitude state machine");
    py::enum_<FixedWingAutopilot::AltitudeMode>(ap, "AltitudeMode")
        .value("HOLD", FixedWingAutopilot::AltitudeMode::HOLD)
        .value("CLIMB", FixedWingAutopilot::AltitudeMode::CLIMB)
        .value("DESCEND", FixedWingAutopilot::AltitudeMode::DESCEND);
    ap.def(py::init<const dynamics::FixedWingParameters &, const FixedWingAutopilotDesign &>(),
           py::arg("parameters"), py::arg("design") = FixedWingAutopilotDesign())
        .def("update", &FixedWingAutopilot::update, py::arg("aircraft"), py::arg("commands"),
             py::arg("dt"))
        .def("roll_hold", &FixedWingAutopilot::roll_hold, py::arg("phi_c"), py::arg("phi"),
             py::arg("p"))
        .def("course_hold", &FixedWingAutopilot::course_hold, py::arg("chi_c"), py::arg("chi"),
             py::arg("dt"))
        .def("sideslip_hold", &FixedWingAutopilot::sideslip_hold, py::arg("beta"), py::arg("dt"))
        .def("pitch_hold", &FixedWingAutopilot::pitch_hold, py::arg("theta_c"), py::arg("theta"),
             py::arg("q"))
        .def("altitude_hold", &FixedWingAutopilot::altitude_hold, py::arg("h_c"), py::arg("h"),
             py::arg("dt"))
        .def("airspeed_with_throttle", &FixedWingAutopilot::airspeed_with_throttle, py::arg("Va_c"),
             py::arg("Va"), py::arg("dt"))
        .def("airspeed_with_pitch", &FixedWingAutopilot::airspeed_with_pitch, py::arg("Va_c"),
             py::arg("Va"), py::arg("dt"))
        .def("reset", &FixedWingAutopilot::reset)
        .def_property_readonly("gains", &FixedWingAutopilot::gains)
        .def_property_readonly("design", &FixedWingAutopilot::design)
        .def_property_readonly("trim", &FixedWingAutopilot::trim)
        .def_property_readonly("altitude_mode", &FixedWingAutopilot::altitude_mode);

    py::class_<Runway>(m, "Runway")
        .def(py::init(
                 [](real_t north, real_t east, real_t heading, real_t length, real_t width) {
                     return Runway{north, east, heading, length, width};
                 }),
             py::arg("north") = 0.0, py::arg("east") = 0.0, py::arg("heading") = 0.0,
             py::arg("length") = 400.0, py::arg("width") = 20.0)
        .def_readwrite("north", &Runway::north)
        .def_readwrite("east", &Runway::east)
        .def_readwrite("heading", &Runway::heading)
        .def_readwrite("length", &Runway::length)
        .def_readwrite("width", &Runway::width);

    py::class_<MissionWaypoint>(m, "MissionWaypoint")
        .def(py::init(
                 [](real_t north, real_t east, real_t altitude) {
                     return MissionWaypoint{north, east, altitude};
                 }),
             py::arg("north"), py::arg("east"), py::arg("altitude"))
        .def_readwrite("north", &MissionWaypoint::north)
        .def_readwrite("east", &MissionWaypoint::east)
        .def_readwrite("altitude", &MissionWaypoint::altitude);

    using S = FixedWingMissionSettings;
    py::class_<S> settings(m, "FixedWingMissionSettings");
    settings.def(py::init<>());
#define BITSIM_SETTING(name) settings.def_readwrite(#name, &S::name)
    BITSIM_SETTING(cruise_airspeed);
    BITSIM_SETTING(approach_airspeed);
    BITSIM_SETTING(rotate_airspeed);
    BITSIM_SETTING(climb_pitch);
    BITSIM_SETTING(clear_height);
    BITSIM_SETTING(glide_slope);
    BITSIM_SETTING(final_length);
    BITSIM_SETTING(aim_distance);
    BITSIM_SETTING(flare_height);
    BITSIM_SETTING(flare_sink_rate);
    BITSIM_SETTING(brake_airspeed);
    BITSIM_SETTING(path_angle);
    BITSIM_SETTING(path_gain);
    BITSIM_SETTING(steering_gain);
#undef BITSIM_SETTING

    py::enum_<MissionPhase>(m, "MissionPhase")
        .value("TAKEOFF_ROLL", MissionPhase::TAKEOFF_ROLL)
        .value("ROTATE", MissionPhase::ROTATE)
        .value("ENROUTE", MissionPhase::ENROUTE)
        .value("APPROACH", MissionPhase::APPROACH)
        .value("FLARE", MissionPhase::FLARE)
        .value("ROLLOUT", MissionPhase::ROLLOUT)
        .value("STOPPED", MissionPhase::STOPPED);

    py::class_<Touchdown>(m, "Touchdown")
        .def_readonly("time", &Touchdown::time)
        .def_readonly("along", &Touchdown::along)
        .def_readonly("across", &Touchdown::across)
        .def_readonly("sink_rate", &Touchdown::sink_rate)
        .def_readonly("airspeed", &Touchdown::airspeed);

    py::class_<PyFixedWingMission>(
        m, "FixedWingMission",
        "Take off from the runway, fly the route, and land back on it, with a copy of the "
        "autopilot")
        .def(py::init<const FixedWingAutopilot &, const Runway &,
                      const std::vector<MissionWaypoint> &, const FixedWingMissionSettings &>(),
             py::arg("autopilot"), py::arg("runway"), py::arg("route"),
             py::arg("settings") = FixedWingMissionSettings())
        .def(
            "update",
            [](PyFixedWingMission &self, const FixedWingDynamics &aircraft, real_t dt)
            { return self.mission.update(aircraft, dt); },
            py::arg("aircraft"), py::arg("dt"))
        .def_property_readonly("phase",
                               [](const PyFixedWingMission &self) { return self.mission.phase(); })
        .def_property_readonly("leg",
                               [](const PyFixedWingMission &self) { return self.mission.leg(); })
        .def_property_readonly("points",
                               [](const PyFixedWingMission &self) { return self.mission.points(); })
        .def_property_readonly("cross_track", [](const PyFixedWingMission &self)
                               { return self.mission.cross_track(); })
        .def_property_readonly("commands", [](const PyFixedWingMission &self)
                               { return self.mission.commands(); })
        .def_property_readonly("touchdown", [](const PyFixedWingMission &self)
                               { return self.mission.touchdown(); })
        .def_property_readonly(
            "autopilot",
            [](PyFixedWingMission &self) -> FixedWingAutopilot & { return self.autopilot; },
            py::return_value_policy::reference_internal)
        .def(
            "runway_coordinates",
            [](const PyFixedWingMission &self, real_t north, real_t east)
            { return self.mission.runway_coordinates(north, east); },
            py::arg("north"), py::arg("east"), "Along and across the runway [m]")
        .def(
            "wheel_height",
            [](const PyFixedWingMission &self, const FixedWingDynamics &aircraft)
            { return self.mission.wheel_height(aircraft); },
            py::arg("aircraft"));

    m.def("mission_phase_name", py::overload_cast<MissionPhase>(&to_string), py::arg("phase"));
}

} // namespace

void bind_control(py::module_ m)
{
    bind_pid_lqr_mpc(m);
    bind_quadrotor_control(m);
    bind_fixed_wing_control(m);
}

} // namespace bitsim::python
