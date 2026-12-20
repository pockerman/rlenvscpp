#ifndef BITSIM_RUNTIME_TASK_BASE_H
#define BITSIM_RUNTIME_TASK_BASE_H

#include "bitsim/bitsim_types.h"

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
/// @brief A message on a topic: its value, and when the data behind it was produced
///
template <typename T> struct Message
{
    /// @brief The value, shared by every subscriber that receives it
    std::shared_ptr<const T> data;

    /// @brief The publisher's clock when its job produced the value [s]: for a sensor driver,
    /// when it read the sensor. Each process has its own clock, so stamps from two processes may
    /// not agree
    real_t stamp{0.0};

    /// @brief The true time of the oldest sensor reading the value comes from [s]. A task's outputs
    /// inherit the oldest origin of the messages its job read; a job that read none is the origin
    /// of what it publishes. The time from the origin to when the value is used is the data's age
    real_t origin{0.0};

    /// @brief The message's number on its topic: 0, 1, 2, ... in the order they were published
    uint_t sequence{0};

    const T &value() const { return *data; }
};

///
/// @ingroup bitsim_runtime
/// @brief A task's subscription to a topic of messages of type T
///
template <typename T> class Subscription
{
  public:
    Subscription() = default;
    explicit Subscription(uint_t id) : id_(id) {}
    uint_t id() const noexcept { return id_; }

  private:
    uint_t id_{0};
};

///
/// @ingroup bitsim_runtime
/// @brief What a task publishes messages of type T on a topic with
///
template <typename T> class Publisher
{
  public:
    Publisher() = default;
    explicit Publisher(uint_t id) : id_(id) {}
    uint_t id() const noexcept { return id_; }

  private:
    uint_t id_{0};
};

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
class TaskContextBase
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
    template <typename T> Subscription<T> subscribe(const std::string &topic)
    {
        return Subscription<T>(subscribe_(topic, typeid(T)));
    }

    ///
    /// @brief Publish messages on a topic; in setup() only
    /// @throws as subscribe()
    ///
    template <typename T> Publisher<T> advertise(const std::string &topic)
    {
        return Publisher<T>(advertise_(topic, typeid(T)));
    }

    ///
    /// @brief Every message queued since the last read, the oldest first; in run() only
    /// @throws std::logic_error outside run()
    ///
    template <typename T> std::vector<Message<T>> take(const Subscription<T> &subscription)
    {
        std::vector<Message<T>> messages;
        for (auto &raw : take_(subscription.id()))
        {
            messages.push_back(convert_<T>(std::move(raw)));
        }
        return messages;
    }

    ///
    /// @brief The newest message, if there has been one; older queued messages are discarded, the
    /// newest is kept; in run() only
    /// @throws std::logic_error outside run()
    ///
    template <typename T> std::optional<Message<T>> latest(const Subscription<T> &subscription)
    {
        auto raw = latest_(subscription.id());
        if (!raw)
        {
            return std::nullopt;
        }
        return convert_<T>(std::move(*raw));
    }

    ///
    /// @brief Publish a value; it leaves when the job finishes; in run() only
    /// @throws std::logic_error outside run()
    ///
    template <typename T> void publish(const Publisher<T> &publisher, T value)
    {
        publish_(publisher.id(), std::make_shared<const T>(std::move(value)));
    }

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
    };

    virtual uint_t subscribe_(const std::string &topic, std::type_index type) = 0;
    virtual uint_t advertise_(const std::string &topic, std::type_index type) = 0;
    virtual std::vector<RawMessage> take_(uint_t subscription) = 0;
    virtual std::optional<RawMessage> latest_(uint_t subscription) = 0;
    virtual void publish_(uint_t publisher, std::shared_ptr<const void> data) = 0;

  private:
    template <typename T> static Message<T> convert_(RawMessage raw)
    {
        return {std::static_pointer_cast<const T>(std::move(raw.data)), raw.stamp, raw.origin,
                raw.sequence};
    }
};

///
/// @ingroup bitsim_runtime
/// @brief A task's code: a driver, an estimator, a planner, a controller
///
/// @details setup() runs once, before the first job: it subscribes and advertises. run() runs
/// once a job, when the job starts: it reads, computes and publishes. The code itself takes no
/// simulated time; the task's ExecutionTimeBase model does.
///
class TaskBase
{
  public:
    virtual ~TaskBase() = default;

    ///
    /// @brief Called once, before the task's first job
    ///
    virtual void setup(TaskContextBase & /*context*/) {}

    ///
    /// @brief One job of the task
    ///
    virtual void run(TaskContextBase &context) = 0;

  protected:
    TaskBase() = default;
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_TASK_BASE_H
