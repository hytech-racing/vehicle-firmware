#ifndef RDC_INTERFACE_TASKS_HPP
#define RDC_INTERFACE_TASKS_HPP

#include "RDC_Constants.hpp"

/* External Includes */
#include "ht_sched.hpp"
#include "ht_task.hpp"

/* Local Interface Includes */
#include "ADCInterface.hpp"
#include "DrivebrainInterface.hpp"
#include "FDCInterface.hpp"
#include "RDCCANInterfaceImpl.hpp"
#include "RSSInterface.hpp"
#include "SystemTimeInterface.h"

/* System Includes (only read by the CAN enqueue tasks) */
#include "DriverlessStateMachine.hpp"

/**
 * @brief Creates every interface singleton (Drivebrain, FDC, RSS, CAN, ADC) and starts Serial. Must run before initializeAllSystems().
 */
void initializeAllInterfaces();

/* CAN Tasks */

/**
 * @brief Sends everything queued in the TELEM (CAN FD) and DV CAN TX buffers.
 */
HT_TASK::TaskResponse clearCANBuffersTask(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info);

/**
 * @brief Decodes every frame received on TELEM and DV CAN since the last run and hands them to the interfaces
 *        (recvTelemSwitch / recvSwitch).
 */
HT_TASK::TaskResponse sampleCANTask(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info);

/**
 * @brief Enqueues DRIVERLESS_STATUS_AND_STARTUP (driverless state, EBS supervisor toggle, EBS solenoid commands) on TELEM.
 */
HT_TASK::TaskResponse enqueueDriverlessStatusCANTask(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info);

/**
 * @brief Enqueues SET_OPERATING_MODE (requests the RSS go to operational mode) on DV CAN.
 */
HT_TASK::TaskResponse enqueueRSSOperatingModeCANTask(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info);

/**
 * @brief Enqueues STRAIN_GAUGES_REAR (raw rear strain gauge counts) on TELEM.
 */
HT_TASK::TaskResponse enqueueStrainGaugeDataCANTask(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info);

/**
 * @brief Enqueues RDC_FW_VERSION (git hash + main/master flag) on TELEM.
 */
HT_TASK::TaskResponse enqueueFirmwareVersionCANTask(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info);

/* ADC Tasks */

/**
 * @brief Samples the ADC channels (EBS / shutdown senses and strain gauges).
 */
HT_TASK::TaskResponse readADCTask(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info);

HT_TASK::TaskResponse debugPrint(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info);

#endif // RDC_INTERFACE_TASKS_HPP
