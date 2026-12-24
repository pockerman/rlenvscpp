#ifndef BITSIM_RUNTIME_TASK_CONTEXT_BASE_H
#define BITSIM_RUNTIME_TASK_CONTEXT_BASE_H

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/clock/process_clock.h"
#include "bitsim/runtime/message.h"
#include "bitsim/runtime/topic_endpoints.h"

#include <boost/noncopyable.hpp>

#include <memory>
#include <optional>
#include <string>
#include <typeindex>
#include <utility>
#include <vector>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief What a task's code sees of where it runs: its clock, its job, and the topics it talks on
///
/// @details A task sees nothing else of the computer it runs on, so the same task can run in a
/// StackSimulation, where the time is simulated, or for real.
///
/// A task subscribes and advertises in setup(), and reads and publishes in run(). A job reads its
/// inputs when it starts, and what it publishes leaves when it finishes: in between, its execution
/// time passes. take() hands over every message queued since the last read; latest() only the
/// newest, which it keeps, so a later latest() with nothing new returns it again.
///
/// A context belongs to the simulation and is passed to the task by reference, never copied.
///
class TaskContextBase : private boost::noncopyable
{
  public:
    virtual ~TaskContextBase() = default;

    ///
    /// @brief The time now on the clock of the task's process, when the job starts [s]
    ///
    virtual real_t now() const = 0;

    ///
    /// @brief The job's number: 0 for the task's first job, then 1, 2, ...
    ///
    virtual uint_t job() const = 0;

    ///
    /// @brief When the job was released, on the clock of the task's process [s]
    ///
    virtual real_t release_time() const = 0;

    ///
    /// @brief The name of the task
    ///
    virtual const std::string &task_name() const = 0;

    ///
    /// @brief Receive the messages of a topic; in setup() only
    /// @throws std::logic_error outside setup()
    /// @throws std::invalid_argument if the topic carries another type
    ///
    template <typename T> Subscription<T> subscribe(const std::string &topic);

    ///
    /// @brief Publish messages on a topic; in setup() only
    /// @throws as subscribe()
    ///
    template <typename T> Publisher<T> advertise(const std::string &topic);

    ///
    /// @brief Every message queued since the last read, the oldest first; in run() only
    /// @throws std::logic_error outside run()
    ///
    template <typename T> std::vector<Message<T>> take(const Subscription<T> &subscription);

    ///
    /// @brief The newest message, if there has been one; older queued messages are discarded, the
    /// newest is kept; in run() only
    /// @throws std::logic_error outside run()
    ///
    template <typename T> std::optional<Message<T>> latest(const Subscription<T> &subscription);

    ///
    /// @brief Publish a value; it leaves when the job finishes; in run() only
    /// @throws std::logic_error outside run()
    ///
    template <typename T> void publish(const Publisher<T> &publisher, T value);

    ///
    /// @brief Correct the clock of the task's process; in run() only
    ///
    /// @details As what the job publishes, the correction takes effect when the job finishes: the
    /// clock jumps by the step then, and runs faster by the rate from then on. The process's
    /// periodic tasks are released by the corrected clock: a step forward skips the releases it
    /// jumps over, a step back delays the next one.
    ///
    /// @throws std::logic_error outside run()
    ///
    virtual void correct_clock(const ClockCorrection &correction) = 0;

  protected:
    TaskContextBase() = default;

    ///
    /// @brief A message whose type is checked by its topic
    ///
    struct RawMessage
    {
        std::shared_ptr<const void> data;
        real_t stamp{0.0};
        real_t origin{0.0};
        uint_t sequence{0};
        real_t received{0.0};
    };

    virtual uint_t subscribe_(const std::string &topic, std::type_index type) = 0;
    virtual uint_t advertise_(const std::string &topic, std::type_index type) = 0;
    virtual std::vector<RawMessage> take_(uint_t subscription) = 0;
    virtual std::optional<RawMessage> latest_(uint_t subscription) = 0;
    virtual void publish_(uint_t publisher, std::shared_ptr<const void> data) = 0;

  private:
    template <typename T> static Message<T> convert_(RawMessage raw);
};

template <typename T> Subscription<T> TaskContextBase::subscribe(const std::string &topic)
{
    return Subscription<T>(subscribe_(topic, typeid(T)));
}

template <typename T> Publisher<T> TaskContextBase::advertise(const std::string &topic)
{
    return Publisher<T>(advertise_(topic, typeid(T)));
}

template <typename T>
std::vector<Message<T>> TaskContextBase::take(const Subscription<T> &subscription)
{
    std::vector<Message<T>> messages;
    for (auto &raw : take_(subscription.id()))
    {
        messages.push_back(convert_<T>(std::move(raw)));
    }
    return messages;
}

template <typename T>
std::optional<Message<T>> TaskContextBase::latest(const Subscription<T> &subscription)
{
    auto raw = latest_(subscription.id());
    if (!raw)
    {
        return std::nullopt;
    }
    return convert_<T>(std::move(*raw));
}

template <typename T> void TaskContextBase::publish(const Publisher<T> &publisher, T value)
{
    publish_(publisher.id(), std::make_shared<const T>(std::move(value)));
}

template <typename T> Message<T> TaskContextBase::convert_(RawMessage raw)
{
    return {std::static_pointer_cast<const T>(std::move(raw.data)), raw.stamp, raw.origin,
            raw.sequence, raw.received};
}

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_TASK_CONTEXT_BASE_H
