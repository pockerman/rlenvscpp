#include "bitsim/runtime/sensor_task.h"

#include <stdexcept>
#include <utility>

namespace bitsim
{
namespace runtime
{

namespace
{
// The sensor, once checked with the topic
std::shared_ptr<sensors::SensorBase> checked(std::shared_ptr<sensors::SensorBase> sensor,
                                             const std::string &topic)
{
    if (!sensor)
    {
        throw std::invalid_argument("SensorTask: a sensor task needs a sensor");
    }
    if (topic.empty())
    {
        throw std::invalid_argument("SensorTask: a sensor task needs a topic");
    }
    return sensor;
}
} // namespace

SensorTask::SensorTask(std::shared_ptr<sensors::SensorBase> sensor, std::string topic)
    : sensor_(checked(std::move(sensor), topic)), topic_(std::move(topic))
{
}

void SensorTask::setup(TaskContextBase &context)
{
    reading_ = context.advertise<sensors::SensorReading>(topic_);
}

void SensorTask::run(TaskContextBase &context)
{
    context.publish(reading_,
                    sensors::SensorReading{sensor_->sensor_name(), sensor_->read_values()});
}

} // namespace runtime
} // namespace bitsim
