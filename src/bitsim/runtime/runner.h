#ifndef BITSIM_RUNTIME_RUNNER_H
#define BITSIM_RUNTIME_RUNNER_H

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/clock/clock.h"
#include "bitsim/runtime/robot_app.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <stdexcept>
#include <vector>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief Why a run ended
///
enum class StopReason
{
    ///
    /// @brief The application said it was done
    ///
    DONE,
    ///
    /// @brief The run lasted as long as it was given
    ///
    DURATION,
    ///
    /// @brief An observer asked to stop
    ///
    OBSERVER
};

///
/// @ingroup bitsim_runtime
/// @brief What happened in a run
///
struct RunStats
{
    StopReason reason{StopReason::DONE};
    ///
    /// @brief The times of the clock when the run started and ended [s]
    ///
    real_t start_time{0.0};
    real_t end_time{0.0};
    ///
    /// @brief How many ticks the runner did, and how many of them called the application's step
    ///
    uint_t n_ticks{0};
    uint_t n_steps{0};
    ///
    /// @brief How many times the runner fell behind by more than a tick and skipped ticks to
    /// catch up; on a board, a sign that it cannot keep up
    ///
    uint_t n_skips{0};
};

///
/// @ingroup bitsim_runtime
/// @brief Runs a robot application on a robot, with a clock
///
/// @details The same loop runs the application in a simulation and on a board; only the clock and
/// the robot differ. Every tick, at the time t, it
/// 1. syncs the robot, RobotInterface::sync(t);
/// 2. reads the sensors that are due, and gives them to the application, RobotApp::on_sensors;
/// 3. calls RobotApp::step when the control period has passed;
/// 4. calls the observers, which see the robot but are not part of the application: a display,
///    a log, or measures that only a simulation knows, such as how far the robot is from where it
///    should be. An observer returns false to stop the run;
/// 5. waits for the next tick, Clock::wait_until: in a simulation this steps the simulation.
///
/// The tick is the shortest of the application's control period and the sampling periods of the
/// robot's sensors, unless Options::tick_period sets it.
///
template <typename RobotInterface> class Runner
{
  public:
    struct Options
    {
        ///
        /// @brief How long to run at most [s]
        ///
        real_t duration{std::numeric_limits<real_t>::infinity()};
        ///
        /// @brief The time between ticks [s]; 0 to take the shortest of the control period and
        /// the sensors' sampling periods
        ///
        real_t tick_period{0.0};
    };

    ///
    /// @brief Sees the robot at the time t [s] after every tick; returns false to stop the run
    ///
    using Observer = std::function<bool(real_t t, RobotInterface &robot)>;

    Runner(Clock &clock, RobotInterface &robot) : clock_(clock), robot_(robot) {}

    void add_observer(Observer observer) { observers_.push_back(std::move(observer)); }

    ///
    /// @brief The tick the runner would use for the application [s]
    ///
    real_t tick_period(const RobotApp<RobotInterface> &app, const Options &options = {}) const
    {
        if (options.tick_period > 0.0)
        {
            return options.tick_period;
        }
        real_t tick = app.control_period();
        for (const auto &sensor : robot_.sensors())
        {
            if (sensor->is_enabled() && sensor->sampling_period() > 0.0)
            {
                tick = std::min(tick, sensor->sampling_period());
            }
        }
        return tick;
    }

    ///
    /// @brief Run the application until it is done, the duration has passed, or an observer
    /// stops it
    ///
    /// @throws std::invalid_argument if the control period is not positive
    ///
    RunStats run(RobotApp<RobotInterface> &app, const Options &options = {})
    {
        const real_t period = app.control_period();
        if (!(period > 0.0))
        {
            throw std::invalid_argument("Runner: the control period must be positive");
        }
        const real_t tick = tick_period(app, options);
        // A tolerance for comparing times that are sums of periods
        const real_t tolerance = 1.0e-9 + 1.0e-6 * tick;

        RunStats stats;
        stats.start_time = clock_.now();
        const real_t end = stats.start_time + options.duration;
        real_t next_step = stats.start_time;
        real_t next_tick = stats.start_time;

        app.setup(robot_);
        while (true)
        {
            const real_t t = clock_.now();
            robot_.sync(t);

            const auto &read = robot_.sensors().update(t);
            if (!read.empty())
            {
                app.on_sensors(read, t);
            }

            if (t + tolerance >= next_step)
            {
                app.step(t, robot_);
                ++stats.n_steps;
                while (next_step <= t + tolerance)
                {
                    next_step += period;
                }
            }
            ++stats.n_ticks;

            bool stopped = false;
            for (auto &observer : observers_)
            {
                stopped = !observer(t, robot_) || stopped;
            }
            if (stopped)
            {
                stats.reason = StopReason::OBSERVER;
                break;
            }
            if (app.done())
            {
                stats.reason = StopReason::DONE;
                break;
            }
            if (t + tolerance >= end)
            {
                stats.reason = StopReason::DURATION;
                break;
            }

            next_tick += tick;
            // Far behind, as a board that cannot keep up: skip the ticks that have passed
            if (clock_.now() > next_tick + tick)
            {
                ++stats.n_skips;
                next_tick += tick * std::floor((clock_.now() - next_tick) / tick);
            }
            clock_.wait_until(std::min(next_tick, end));
        }

        app.teardown(robot_);
        robot_.sync(clock_.now());
        stats.end_time = clock_.now();
        return stats;
    }

  private:
    Clock &clock_;
    RobotInterface &robot_;
    std::vector<Observer> observers_;
};

///
/// @ingroup bitsim_runtime
/// @brief Runs applications for differential drive robots
///
using DiffDriveRunner = Runner<DiffDriveInterfaceBase>;

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_RUNNER_H
