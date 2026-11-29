#ifndef HT_TASK_HPP
#define HT_TASK_HPP

#include <algorithm>
#include <cstdint>
#include <functional>

namespace HT_TASK
{
    enum TaskState
    {
        UNINITIALIZED = 0,
        RUNNING = 1,
        KILLED = 2,
        NumStates
    };

    enum TaskResponse
    {
        YIELD = 0, // If the task should run again (not permanently end)
        EXIT = 1,  // If the task should permanently end
    };

    class TaskInfo
    {
      public:
        TaskState state;
        uint32_t executionIntervalMicros;
        uint32_t lastExecutionMicros;
        uint32_t nextExecutionMicros;
        uint32_t filteredExecutionDurationMicros;
        uint32_t executions;
        unsigned int id;
        // use priority to enforce ordering when multiple tasks execute on the same scheduling cycle
        unsigned int priority; // 0 is highest priority.
        bool isIntervalFunction;

        TaskInfo()
            : state(TaskState::UNINITIALIZED),
              executionIntervalMicros(1),
              lastExecutionMicros(0),
              nextExecutionMicros(0),
              filteredExecutionDurationMicros(0),
              executions(0),
              id(0),
              priority(0),
              isIntervalFunction(false)
        {
        }
    };

    // Use this to declare a task without a setup or loop
    inline TaskResponse DUMMY_FUNCTION(const uint32_t& timeMicros, const TaskInfo& taskInfo)
    {
        (void)timeMicros; ///unused
        (void)taskInfo;
        return TaskResponse::YIELD;
    }

    class Task
    {
      public:
        TaskInfo _taskInfo;
        std::function<TaskResponse(const uint32_t&, const TaskInfo&)> _setup;
        std::function<TaskResponse(const uint32_t&, const TaskInfo&)> _loop;

        // Interval task constructor (keeps int priority parameter)
        Task(
            std::function<TaskResponse(const uint32_t&, const TaskInfo&)> setup,
            std::function<TaskResponse(const uint32_t&, const TaskInfo&)> loop,
            int priority,
            uint32_t executionIntervalMicros)
            : _taskInfo(TaskInfo()), _setup(std::move(setup)), _loop(std::move(loop))
        {
            _taskInfo.executionIntervalMicros = executionIntervalMicros;
            _taskInfo.isIntervalFunction = true;
            _taskInfo.priority = static_cast<unsigned int>(std::max(0, priority));
        }

        // Idle task constructor with priority (keeps int priority parameter)
        Task(
            std::function<TaskResponse(const uint32_t&, const TaskInfo&)> setup,
            std::function<TaskResponse(const uint32_t&, const TaskInfo&)> loop,
            int priority)
            : _taskInfo(TaskInfo()), _setup(std::move(setup)), _loop(std::move(loop))
        {
            _taskInfo.isIntervalFunction = false;
            _taskInfo.priority = static_cast<unsigned int>(std::max(0, priority));
        }

        // default constructor
        Task()
            : Task(DUMMY_FUNCTION, DUMMY_FUNCTION, 0) {}
    };
} // namespace HT_TASK
#endif // HT_TASK_HPP
