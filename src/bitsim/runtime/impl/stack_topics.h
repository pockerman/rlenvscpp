#ifndef BITSIM_RUNTIME_IMPL_STACK_TOPICS_H
#define BITSIM_RUNTIME_IMPL_STACK_TOPICS_H

/**
 * \file
 * \brief A StackSimulation's topics and the tasks at their two ends.
 */

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/impl/stack_chains.h"
#include "bitsim/runtime/impl/stack_messages.h"
#include "bitsim/runtime/impl/stack_time.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/topic_config.h"

#include <deque>
#include <optional>
#include <typeindex>
#include <vector>

namespace bitsim
{
namespace runtime
{
namespace impl
{

///
/// @brief A topic: its configuration, its type, its subscribers and what went through it
///
struct Topic
{
    // configured: added with add_topic(), not only used by a task
    Topic(const TopicConfig &config, bool configured);

    TopicConfig config;
    bool configured;
    // the latencies of TopicConfig, in Time
    Time same_process;
    Time same_core;
    Time other_core;
    // the type of its messages, once a task has used it
    std::optional<std::type_index> type;
    // its TopicSubscribers
    std::vector<uint_t> subscribers;
    // the chains it is on, and where
    std::vector<ChainLink> chains;
    TopicStats stats;
};

///
/// @brief A task's subscription to a topic, and the messages it has queued
///
struct TopicSubscriber
{
    TopicSubscriber(uint_t task, uint_t topic) : task(task), topic(topic) {}

    uint_t task;
    uint_t topic;
    // whether a message releases a job of the task
    bool trigger{false};
    std::deque<StoredMessage> queue;
};

///
/// @brief A task's right to publish on a topic
///
struct TopicPublisher
{
    TopicPublisher(uint_t task, uint_t topic) : task(task), topic(topic) {}

    uint_t task;
    uint_t topic;
};

} // namespace impl
} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_IMPL_STACK_TOPICS_H
