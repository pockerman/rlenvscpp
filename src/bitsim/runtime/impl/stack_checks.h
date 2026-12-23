#ifndef BITSIM_RUNTIME_IMPL_STACK_CHECKS_H
#define BITSIM_RUNTIME_IMPL_STACK_CHECKS_H

/**
 * \file
 * \brief The checks a StackSimulation runs on what is added to it, before it adds it. Each throws
 * std::invalid_argument, saying what is wrong.
 */

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/chain_config.h"
#include "bitsim/runtime/core_config.h"
#include "bitsim/runtime/impl/stack_chains.h"
#include "bitsim/runtime/impl/stack_scheduling.h"
#include "bitsim/runtime/plant_base.h"
#include "bitsim/runtime/process_config.h"
#include "bitsim/runtime/task_config.h"
#include "bitsim/runtime/topic_config.h"

#include <memory>
#include <string>
#include <vector>

namespace bitsim
{
namespace runtime
{
namespace impl
{

void check_core(const CoreConfig &config, const std::vector<Core> &cores);

// Checks cores to be added together: each, and that no name is given twice
void check_cores(const std::vector<std::string> &names, const std::vector<Core> &cores);

// Checks a process, and returns the index of its core
uint_t check_process(const ProcessConfig &config, const std::vector<Core> &cores,
                     const std::vector<Process> &processes);

// Checks a task, and returns the index of its process
uint_t check_task(const TaskConfig &config, const std::vector<Process> &processes,
                  const std::vector<Task> &tasks);

void check_topic(const TopicConfig &config);

// Checks a chain: a name not taken, at least two topics, none twice
void check_chain(const ChainConfig &config, const std::vector<Chain> &chains);

// Checks a plant and its step
void check_plant(const std::shared_ptr<PlantBase> &plant, real_t step);

// Checks that the simulation has no plant yet: it has one at most
void check_no_plant(bool has_plant);

} // namespace impl
} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_IMPL_STACK_CHECKS_H
