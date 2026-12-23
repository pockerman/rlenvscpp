#ifndef BITSIM_RUNTIME_STACK_SIMULATION_H
#define BITSIM_RUNTIME_STACK_SIMULATION_H

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/runtime/chain_config.h"
#include "bitsim/runtime/core_config.h"
#include "bitsim/runtime/plant_base.h"
#include "bitsim/runtime/process_config.h"
#include "bitsim/runtime/stack_context.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/task_base.h"
#include "bitsim/runtime/task_config.h"
#include "bitsim/runtime/topic_config.h"

#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief How a StackSimulation runs
///
struct StackSimulationOptions
{
    /// @brief The seed of the execution times
    uint_t seed{42};

    /// @brief Keep a trace of every event; without it only the statistics are kept
    bool trace{true};
};

///
/// @ingroup bitsim_runtime
/// @brief A discrete-event simulation of a robot's software: tasks whose jobs take time, on cores
/// that schedule them
///
/// @details Tasks run in processes, and processes are pinned to cores. A process runs its tasks on
/// threads, by its Executor: a thread per task, or one thread for all. Each core schedules the
/// threads pinned to it.
///
/// Nothing runs in parallel. The simulation keeps a queue of events in time order and handles them
/// one by one: at each time, jobs finishing, then time slices ending, then deadlines passing, then
/// jobs being released, and then each core chooses what runs next. A task's code runs instantly
/// when its job starts; the job then holds its thread for its execution time, drawn from its
/// ExecutionTimeBase model with the simulation's seed. So a run depends only on its configuration
/// and seed.
///
/// The cores schedule as Linux does. A ready real-time thread, FIFO or ROUND_ROBIN, runs before
/// any NORMAL one. Among real-time threads the highest priority runs; a thread that becomes ready
/// goes behind the ready threads of its priority, and a thread that is preempted goes back in front
/// of them. ROUND_ROBIN threads of equal priority take turns at the end of each slice; one
/// preempted keeps what is left of its slice. NORMAL threads share what is left fairly, as
/// CoreConfig describes. A job released while its thread is busy waits for it.
///
/// Times are kept in whole nanoseconds, so releases do not drift and results worked out by hand
/// come out exactly.
///
/// With a plant, set_plant(), the robot is simulated with its software: the plant is stepped
/// before the events of each time are handled, so the tasks that read its sensors and command it
/// see it as it is at that time.
///
/// The simulation can be advanced in steps, with run_until(), and reported on at any point.
///
/// Chains, add_chain(), follow sensor readings along a path of topics, to measure how long the
/// stack takes to act on them.
///
/// A stack can be described in JSON, a stack file, and read with from_file() or from_json();
/// stack_file.h says what each entry holds.
///
class StackSimulation
{
  public:
    explicit StackSimulation(const StackSimulationOptions &options = {});
    ~StackSimulation();

    StackSimulation(const StackSimulation &) = delete;
    StackSimulation &operator=(const StackSimulation &) = delete;
    StackSimulation(StackSimulation &&) noexcept;
    StackSimulation &operator=(StackSimulation &&) noexcept;

    ///
    /// @brief The stack a JSON object describes: its "cores", "processes", "topics", "tasks" and
    /// "chains", in that order, as stack_file.h reads them; the "plant_step" if the context has a
    /// plant; and "ideal": true to give every task no execution time, every topic no latency and no
    /// loss, and every process a perfect clock
    ///
    /// @details A task with a "type" gets its code from the TaskRegistry, with the context; one
    /// without only takes time. A key no entry takes is an error, so a misspelt one is not ignored.
    /// After it, add_ calls can add more, and task() gives a task's code.
    ///
    /// @throws std::invalid_argument for an entry that is missing, of the wrong kind, or not taken
    /// where it is, naming the entry; for a plant without a "plant_step" or the reverse; or as the
    /// add_ methods and TaskRegistry::create() throw
    ///
    static StackSimulation from_json(const nlohmann::json &stack, const StackContext &context,
                                     const StackSimulationOptions &options);

    ///
    /// @brief The stack the JSON file describes, as from_json()
    /// @throws std::runtime_error for a file that cannot be read, std::invalid_argument for one
    /// that is not JSON, or as from_json()
    ///
    static StackSimulation from_file(const std::filesystem::path &file, const StackContext &context,
                                     const StackSimulationOptions &options);

    ///
    /// @brief Add a core; the add_ methods return the simulation, so calls can be chained
    /// @throws std::invalid_argument for an empty or repeated name, or a slice or granularity that
    /// is not positive
    /// @throws std::logic_error once the simulation has started
    ///
    StackSimulation &add_core(const CoreConfig &config);

    ///
    /// @brief Add cores of these names, with the defaults of CoreConfig. They are all checked
    /// before any is added, so on an exception none is
    /// @throws as add_core(), and for a name given twice
    ///
    StackSimulation &add_cores(const std::vector<std::string> &names);

    ///
    /// @throws std::invalid_argument for an empty or repeated name, an unknown core, a priority or
    /// nice value out of range
    /// @throws std::logic_error once the simulation has started
    ///
    StackSimulation &add_process(const ProcessConfig &config);

    ///
    /// @brief Set how a topic queues, delays and loses its messages; a topic not added has the
    /// defaults of TopicConfig
    /// @throws std::invalid_argument for an empty or repeated name, a depth of 0, a negative
    /// latency, or a loss outside [0, 1)
    /// @throws std::logic_error once the simulation has started
    ///
    StackSimulation &add_topic(const TopicConfig &config);

    ///
    /// @brief Add a task, with its code; with no code its jobs only take time
    /// @throws std::invalid_argument for an empty or repeated name, an unknown process, a period
    /// that is not positive, a negative offset or deadline, a priority out of range or where the
    /// process does not take one, or no execution time model
    /// @throws std::logic_error once the simulation has started
    ///
    StackSimulation &add_task(const TaskConfig &config, std::shared_ptr<TaskBase> code = nullptr);

    ///
    /// @brief Follow a chain of topics: StackReport::chains gives its end-to-end latency and data
    /// age. Its topics are checked when the simulation starts, once the tasks have said what they
    /// use
    /// @throws std::invalid_argument for an empty or repeated name, fewer than two topics, or a
    /// topic given twice
    /// @throws std::logic_error once the simulation has started
    ///
    StackSimulation &add_chain(const ChainConfig &config);

    ///
    /// @brief Simulate the robot too: step the plant by step seconds, so that before the events
    /// of a time are handled it has been advanced to the last step at or before that time
    /// @throws std::invalid_argument for no plant, a step that is not positive, or a plant set
    /// already
    /// @throws std::logic_error once the simulation has started
    ///
    StackSimulation &set_plant(std::shared_ptr<PlantBase> plant, real_t step);

    ///
    /// @brief Handle every event up to the true time t [s]; the first call sets up the tasks
    /// @throws std::invalid_argument for a time before now(); from a task's setup(), for a topic
    /// used with two types; or for a chain with a topic no task uses, no task that publishes its
    /// first topic or reads its last, or two topics in a row that no task links, reading the one
    /// and publishing the other
    /// @throws std::logic_error from a task that subscribes or advertises outside setup(), or
    /// reads, publishes or corrects its clock outside run()
    ///
    void run_until(real_t t);

    ///
    /// @brief Run for duration seconds from now, and report
    ///
    StackReport run(real_t duration);

    ///
    /// @brief The simulated true time [s]
    ///
    real_t now() const noexcept;

    ///
    /// @brief The trace and statistics from the start to now()
    ///
    StackReport report() const;

    ///
    /// @brief The code of a task, by name: none for a task that only takes time. A stack read from
    /// a file built its tasks itself; this is how the application gets them back
    /// @throws std::out_of_range for a task the simulation does not have
    ///
    std::shared_ptr<TaskBase> task(const std::string &name) const;

    ///
    /// @brief The code of a task, as task(), of the type T; none if it is not a T
    /// @throws as task()
    ///
    template <typename T> std::shared_ptr<T> task(const std::string &name) const
    {
        return std::dynamic_pointer_cast<T>(task(name));
    }

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_STACK_SIMULATION_H
