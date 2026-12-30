#ifndef RDC_SYSTEM_TASKS_HPP
#define RDC_SYSTEM_TASKS_HPP

#include "RDC_Constants.hpp"

/* External Includes */
#include "ht_task.hpp"

/* Local Interface Includes */
#include "ADCInterface.hpp"
#include "DrivebrainInterface.hpp"
#include "FDCInterface.hpp"
#include "SystemTimeInterface.h"

/* System Includes */
#include "DriverlessStateMachine.hpp"
#include "DriverlessSystem.hpp"
#include "WatchdogSystem.hpp"

/**
 * @brief Creates the driverless system and state machine, wired to the interfaces. Must run after initializeAllInterfaces().
 */
void initializeAllSystems();

/* State Machine Tasks */
HT_TASK::TaskResponse runTickStateMachine(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info);

/* Watchdog Tasks */
HT_TASK::TaskResponse initWatchdog(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info);
HT_TASK::TaskResponse runKickWatchdog(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info);

#endif // RDC_SYSTEM_TASKS_HPP
