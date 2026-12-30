#ifndef RDC_INTERFACE_TASKS_HPP
#define RDC_INTERFACE_TASKS_HPP

#include "RDC_Constants.hpp"

/* External Includes */
#include "ht_sched.hpp"
#include "ht_task.hpp"

/* Local Interface Includes */
#include "ADCInterface.hpp"
#include "CoreRDCCANInterface.hpp"
#include "DrivebrainInterface.hpp"
#include "FDCInterface.hpp"
#include "RSSInterface.hpp"
#include "SystemTimeInterface.h"

/* System Includes (only read by the CAN enqueue tasks) */
#include "DriverlessStateMachine.hpp"

/**
 * @brief Creates every interface singleton (Drivebrain, FDC, RSS, CAN, ADC) and starts Serial. Must run before initializeAllSystems().
 */
void initializeAllInterfaces();

/* CAN Tasks */
HT_TASK::TaskResponse handleSendAllCanData(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info);
HT_TASK::TaskResponse enqueueFDCControlDVState(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info);
HT_TASK::TaskResponse enqueueRSSOperatingMode(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info);
HT_TASK::TaskResponse enqueueStrainGaugeData(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info);

/**
 * @brief Enqueues RDC_FW_VERSION (git hash + main/master flag) on the rear aux bus.
 */
HT_TASK::TaskResponse enqueueFirmwareVersion(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info);

/* Background Tasks */
HT_TASK::TaskResponse handleAsyncMain(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info);

HT_TASK::TaskResponse debugPrint(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info);

#endif // RDC_INTERFACE_TASKS_HPP
