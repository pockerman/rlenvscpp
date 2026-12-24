#ifndef BITSIM_EXAMPLES_CLOCK_SYNC_TASKS_H
#define BITSIM_EXAMPLES_CLOCK_SYNC_TASKS_H

// The tasks of clock_sync: a driver that publishes a reading at each job, an IMU's or a camera's,
// and the fusion, which pairs each image with the IMU reading whose stamp is nearest the image's,
// as a visual-inertial estimator does. Only the stamps matter here, not what is read.

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/message.h"
#include "bitsim/runtime/stack_context.h"
#include "bitsim/runtime/task_base.h"
#include "bitsim/runtime/task_context_base.h"
#include "bitsim/runtime/task_registry.h"
#include "bitsim/utils/io/json_file_reader.h"

#include <algorithm>
#include <cmath>
#include <deque>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace clock_sync
{

using bitsim::real_t;
using bitsim::uint_t;
using bitsim::runtime::Message;
using bitsim::runtime::StackContext;
using bitsim::runtime::TaskBase;
using bitsim::runtime::TaskContextBase;
using bitsim::runtime::TaskRegistry;
using json = nlohmann::json;

// A sensor driver: each job reads the sensor and publishes the reading, stamped by its process's
// clock
class DriverTask final : public TaskBase
{
  public:
    explicit DriverTask(std::string topic) : topic_(std::move(topic)) {}

    void setup(TaskContextBase &context) override { out_ = context.advertise<uint_t>(topic_); }
    void run(TaskContextBase &context) override { context.publish(out_, context.job()); }

  private:
    std::string topic_;
    bitsim::runtime::Publisher<uint_t> out_;
};

// How well the fusion paired the images with the IMU readings taken at the same time
struct PairingStats
{
    // the true time of the IMU reading taken less that of the image, for each image [s]
    std::vector<real_t> errors;
    // the images paired with the IMU reading nearest them in true time
    uint_t n_right{0};
};

// The fusion: it keeps the newest IMU readings, and pairs each image with the one whose stamp is
// nearest the image's. The images come from another process, stamped by its clock; how far the
// pair is apart in true time is the error a wrong clock makes
class FusionTask final : public TaskBase
{
  public:
    FusionTask(std::string imu, std::string image, uint_t buffer);

    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

    const PairingStats &pairing_stats() const noexcept { return pairing_stats_; }

  private:
    void pair(const Message<uint_t> &image);

    std::string imu_name_;
    std::string image_name_;
    uint_t buffer_;
    bitsim::runtime::Subscription<uint_t> imu_;
    bitsim::runtime::Subscription<uint_t> image_;
    std::deque<Message<uint_t>> readings_;
    PairingStats pairing_stats_;
};

inline FusionTask::FusionTask(std::string imu, std::string image, uint_t buffer)
    : imu_name_(std::move(imu)), image_name_(std::move(image)), buffer_(buffer)
{
}

inline void FusionTask::setup(TaskContextBase &context)
{
    imu_ = context.subscribe<uint_t>(imu_name_);
    image_ = context.subscribe<uint_t>(image_name_);
}

inline void FusionTask::run(TaskContextBase &context)
{
    for (auto &reading : context.take(imu_))
    {
        readings_.push_back(std::move(reading));
        if (readings_.size() > buffer_)
        {
            readings_.pop_front();
        }
    }
    for (const auto &image : context.take(image_))
    {
        pair(image);
    }
}

inline void FusionTask::pair(const Message<uint_t> &image)
{
    if (readings_.empty())
    {
        return;
    }
    const auto nearest = [&](auto time_of)
    {
        return *std::min_element(readings_.begin(), readings_.end(),
                                 [&](const Message<uint_t> &a, const Message<uint_t> &b) {
                                     return std::abs(time_of(a) - time_of(image)) <
                                            std::abs(time_of(b) - time_of(image));
                                 });
    };
    // What the fusion can see, the stamps; and what it should have taken, by the true times
    const auto taken = nearest([](const Message<uint_t> &m) { return m.stamp; });
    const auto right = nearest([](const Message<uint_t> &m) { return m.origin; });
    pairing_stats_.errors.push_back(taken.origin - image.origin);
    pairing_stats_.n_right += taken.sequence == right.sequence ? 1 : 0;
}

// The task types "driver", with its key "publishes", and "fusion", with "imu", "image" and
// "buffer", the number of IMU readings it keeps
inline void register_task_types()
{
    TaskRegistry::register_type("driver", {[](const json &task, const StackContext &) {
                                               return std::make_shared<DriverTask>(
                                                   task.at("publishes").get<std::string>());
                                           },
                                           {"publishes"}});
    TaskRegistry::register_type(
        "fusion", {[](const json &task, const StackContext &)
                   {
                       return std::make_shared<FusionTask>(
                           task.at("imu").get<std::string>(), task.at("image").get<std::string>(),
                           bitsim::utils::io::get_positive<uint_t>(task, "buffer"));
                   },
                   {"imu", "image", "buffer"}});
}

} // namespace clock_sync
#endif // BITSIM_EXAMPLES_CLOCK_SYNC_TASKS_H
