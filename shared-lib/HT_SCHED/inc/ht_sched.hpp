#ifndef __HT_SCHED__
#define __HT_SCHED__

#include "ht_task.hpp"

#include <array>
#include <cstdint>
#include <functional>
#include <limits>

namespace HT_SCHED
{
    inline constexpr uint32_t HT_SCHED_MAX_TASKS = 32;
    class Scheduler
    {
      public:
        // Singleton patterning
        static Scheduler& getInstance()
        {
            static Scheduler instance;
            return instance;
        }

        Scheduler(const Scheduler&) = delete;
        Scheduler& operator=(const Scheduler&) = delete;
        Scheduler(Scheduler&&) = delete;
        Scheduler& operator=(Scheduler&&) = delete;

        void setTimingFunction(std::function<uint32_t()> microsFunction);
        bool schedule(HT_TASK::Task& task);
        void run();

        // init function for SchedMon task
        HT_TASK::TaskResponse initSchedMon(const uint32_t& sysMicros, const HT_TASK::TaskInfo& taskInfo);
        // loop for SchedMon task
        HT_TASK::TaskResponse schedMon(const uint32_t& sysMicros, const HT_TASK::TaskInfo& taskInfo);

        const float& getPeriodicUtilization() const;
        const float& getIdleUtilization() const;
        const float& getSchedulerUtilization() const;

      private:
        Scheduler() = default;
        std::array<HT_TASK::Task*, HT_SCHED_MAX_TASKS> _taskQueue{}; // ordered list of task object pointers
        uint32_t _numTasks{0};
        std::function<uint32_t()> _microsFunction{};
        uint32_t _timeOfNextExec{std::numeric_limits<uint32_t>::max()}; // time at which the next scheduled function must trigger
        uint32_t _intervalExecTimer{0};                                 // accumulation of time spent executing scheduled tasks
        uint32_t _idleExecTimer{0};                                     // accumulation of time spent executing idle tasks
        uint32_t _schedulerExecTimer{0};                                // accumulation of time spent in the scheduler

        // variables for SchedMon
        float periodicUtilization{0.0f};  // CPU utilization of periodic tasks
        float idleUtilization{0.0f};      // CPU utilization of idle tasks
        float schedulerUtilization{0.0f}; // CPU utilization of the scheduler
    };
} // namespace HT_SCHED

#endif // __HT_SCHED__
