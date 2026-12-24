#ifndef BITSIM_RUNTIME_DIFF_DRIVE_APP_TASKS_H
#define BITSIM_RUNTIME_DIFF_DRIVE_APP_TASKS_H

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/diff_drive_interface_base.h"
#include "bitsim/runtime/robot_app.h"
#include "bitsim/runtime/task_base.h"

#include <boost/noncopyable.hpp>

#include <memory>
#include <string>
#include <vector>

namespace bitsim
{
namespace runtime
{

namespace impl
{
struct DiffDriveAppState;
} // namespace impl

///
/// @ingroup bitsim_runtime
/// @brief A topic of a DiffDriveApp's sensor task, and the sensor whose readings it carries
///
struct AppSensorTopic
{
    /// @brief The topic, on which a SensorTask publishes the sensor's readings
    std::string topic;

    /// @brief The sensor's name among the robot's, SensorManager::get()
    std::string sensor;
};

///
/// @ingroup bitsim_runtime
/// @brief The topics of a DiffDriveApp's step task
///
struct AppStepTopics
{
    /// @brief The topic of the robot's odometry, a DiffDriveInterfaceBase::Pose, as a
    /// DiffDriveOdometryTask publishes it
    std::string odometry;

    /// @brief The topic of its commands, a control::cmds::DiffDriveVelocityCmd, for a
    /// DiffDriveCommandTask
    std::string command;
};

///
/// @ingroup bitsim_runtime
/// @brief A DiffDriveApp, written for a Runner, as two tasks of a StackSimulation
///
/// @details The application runs unchanged; only what it is given changes. Its sensors and its
/// motors are tasks of their own, which talk to it over topics, and it is two tasks:
///
/// - a **sensor task**, sensor_task(), released by its topics, TaskConfig::triggers, hands the
///   application each reading as it arrives: it puts the reading's values in the sensor,
///   sensors::SensorBase::set_values(), and calls RobotApp::on_sensors() with that sensor and the
///   reading's stamp. The readings of one job are handed over in the order they arrived. An
///   application may have several sensor tasks, each with topics of its own, as a program has a
///   thread for its lidar and another for its IMU: each takes as long as the work on its readings;
/// - the **step task**, step_task(), periodic with the application's control period, calls
///   RobotApp::step() with the robot over topics: its odometry() is the newest pose that arrived on
///   the odometry topic, a default pose until one has, and set_velocity() and stop() publish a
///   command. RobotApp::setup() is called when the step task is set up.
///
/// What differs from a Runner:
///
/// - the application sees what arrived, as late as the topics and the tasks made it; a sensor
///   read directly in step() shows the driver's newest read, which may not have arrived yet, so
///   read the sensors in on_sensors();
/// - the robot can be commanded only in the tasks' jobs, not in RobotApp::setup();
/// - RobotApp::teardown() is not called; once RobotApp::done(), the tasks call the application no
///   more, and done() says so.
///
/// The tasks share the application. In a SINGLE_THREADED process their jobs take turns; in a
/// THREAD_PER_TASK process they can overlap, as two threads of a robot's program do. A
/// StackSimulation runs a job's code at its start, so the application needs no lock to run in
/// one; on a robot it would.
///
class DiffDriveAppTasks : private boost::noncopyable
{
  public:
    ///
    /// @param app the application
    /// @param robot the robot: its sensors are the application's, RobotInterfaceBase::sensors();
    /// the application drives it only through the tasks of the topics
    /// @throws std::invalid_argument for no application or no robot
    ///
    DiffDriveAppTasks(std::shared_ptr<DiffDriveApp> app,
                      std::shared_ptr<DiffDriveInterfaceBase> robot);

    ~DiffDriveAppTasks();

    ///
    /// @brief A task that hands the application the readings of its topics; release it by them
    ///
    /// @throws std::invalid_argument for no topics, an empty topic, a topic given twice or to
    /// another sensor task, or a sensor the robot does not have
    ///
    std::shared_ptr<TaskBase> sensor_task(const std::vector<AppSensorTopic> &topics);

    ///
    /// @brief The task that calls the application's step(); give it the application's control
    /// period
    ///
    /// @throws std::invalid_argument for an empty topic
    /// @throws std::logic_error if the task was made already
    ///
    std::shared_ptr<TaskBase> step_task(const AppStepTopics &topics);

    ///
    /// @brief The application
    ///
    const DiffDriveApp &app() const noexcept;

    ///
    /// @brief Whether the application is done, RobotApp::done(), so that the tasks call it no more
    ///
    bool done() const;

  private:
    std::shared_ptr<impl::DiffDriveAppState> state_;
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_DIFF_DRIVE_APP_TASKS_H
