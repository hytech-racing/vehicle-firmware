#include "RDC_Constants.hpp"
#include "RDC_InterfaceTasks.hpp"
#include "RDC_SystemTasks.hpp"
#include "SharedFirmwareTypes.h"

#include <Arduino.h>

/* Scheduler Setup */
HT_SCHED::Scheduler& scheduler = HT_SCHED::Scheduler::getInstance();

/* Task Declarations */
HT_TASK::Task sample_CAN_task(HT_TASK::DUMMY_FUNCTION, &sampleCANTask, RDCConstants::SAMPLE_CAN_PRIORITY, RDCConstants::SAMPLE_CAN_PERIOD_US);
HT_TASK::Task send_CAN_task(HT_TASK::DUMMY_FUNCTION, &clearCANBuffersTask, RDCConstants::SEND_CAN_PRIORITY, RDCConstants::SEND_CAN_PERIOD_US);
HT_TASK::Task read_ADC_task(HT_TASK::DUMMY_FUNCTION, &readADCTask, RDCConstants::READ_ADC_PRIORITY, RDCConstants::READ_ADC_PERIOD_US);

HT_TASK::Task enqueue_driverless_status_CAN_task(
    HT_TASK::DUMMY_FUNCTION,
    &enqueueDriverlessStatusCANTask,
    RDCConstants::ENQUEUE_DRIVERLESS_STATUS_PRIORITY,
    RDCConstants::ENQUEUE_DRIVERLESS_STATUS_PERIOD_US);

HT_TASK::Task enqueue_rss_operating_mode_CAN_task(
    HT_TASK::DUMMY_FUNCTION,
    &enqueueRSSOperatingModeCANTask,
    RDCConstants::ENQUEUE_RSS_OPERATING_MODE_PRIORITY,
    RDCConstants::ENQUEUE_RSS_OPERATING_MODE_PERIOD_US);

HT_TASK::Task enqueue_strain_gauge_data_CAN_task(
    HT_TASK::DUMMY_FUNCTION,
    &enqueueStrainGaugeDataCANTask,
    RDCConstants::ENQUEUE_STRAIN_GAUGE_DATA_PRIORITY,
    RDCConstants::ENQUEUE_STRAIN_GAUGE_DATA_PERIOD_US);

HT_TASK::Task enqueue_fw_version_CAN_task(
    HT_TASK::DUMMY_FUNCTION,
    &enqueueFirmwareVersionCANTask,
    RDCConstants::FW_VERSION_CAN_PRIORITY,
    RDCConstants::FW_VERSION_CAN_PERIOD_US);

HT_TASK::Task run_tick_state_machine_task(
    HT_TASK::DUMMY_FUNCTION,
    &runTickStateMachine,
    RDCConstants::TICK_STATE_MACHINE_PRIORITY,
    RDCConstants::TICK_STATE_MACHINE_PERIOD_US);

HT_TASK::Task kick_watchdog_task(&initWatchdog, &runKickWatchdog, RDCConstants::KICK_WATCHDOG_PRIORITY, RDCConstants::KICK_WATCHDOG_PERIOD_US);

HT_TASK::Task debug_print_task(HT_TASK::DUMMY_FUNCTION, &debugPrint, RDCConstants::DEBUG_PRINT_PRIORITY, RDCConstants::DEBUG_PRINT_PERIOD_US);

void setup()
{
    initializeAllInterfaces();
    initializeAllSystems();

    scheduler.setTimingFunction(micros);

    scheduler.schedule(sample_CAN_task);
    scheduler.schedule(send_CAN_task);
    scheduler.schedule(enqueue_driverless_status_CAN_task);
    scheduler.schedule(enqueue_rss_operating_mode_CAN_task);
    scheduler.schedule(enqueue_strain_gauge_data_CAN_task);
    scheduler.schedule(enqueue_fw_version_CAN_task);

    scheduler.schedule(kick_watchdog_task);
    scheduler.schedule(run_tick_state_machine_task);
    scheduler.schedule(read_ADC_task);

    // scheduler.schedule(debug_print_task);
}

void loop()
{
    scheduler.run();
}
