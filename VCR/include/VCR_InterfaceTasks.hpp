#ifndef VCR_INTERFACE_TASKS_HPP
#define VCR_INTERFACE_TASKS_HPP

#include "VCR_Constants.hpp"
#include "VCR_Inverters.hpp"
#include "controls.hpp"

/* External Includes */
#include "CANInterface.h"

#include <Logger.h>
#include <ht_task.hpp>

/* Local Interface Includes */
#include "ACUInterface.hpp"
#include "ADCInterface.hpp"
#include "DrivebrainInterface.hpp"
#include "FirmwareVersionCAN.hpp"
#include "FlowmeterInterface.hpp"
#include "SystemTimeInterface.h"
#include "TTPMSInterface.hpp"
#include "VCRCANInterfaceImpl.hpp"
#include "VCREthernetInterface.hpp"
#include "VCRIRTempInterface.hpp"
#include "WatchdogInterface.hpp"

/* Local System Includes */
#include "VehicleStateMachine.hpp"


/**
 * Init Functions - to be called in setup@
 */
void initialize_all_interfaces();

/**
 * Ticks the ADS7953: converts the last finished sweep (all 16 channels) and starts the next one
 * (non-blocking, DMA). Also updates the filtered load cell / sus pot values.
 */
::HT_TASK::TaskResponse run_read_adc_task(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

/**
 * Reads the signals wired directly to Teensy pins (OK senses, THERM_3) with analogRead() (blocking).
 */
::HT_TASK::TaskResponse run_read_teensy_adc_task(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

/**
 * This task will tick the AMS system and will update the software shutdown if necessary.
 */
::HT_TASK::TaskResponse update_acu_heartbeat(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

/**
 * This task will fetch the watchdog state from WatchdogSystem and write it to the watchdog pin.
 */
::HT_TASK::TaskResponse run_kick_watchdog(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

/**
 * This task reads the received pedals data and determines whether to turn on the brake light or not.
 */
::HT_TASK::TaskResponse run_update_brakelight_task(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);


::HT_TASK::TaskResponse enable_motor_cooling(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

::HT_TASK::TaskResponse enable_inverter_cooling(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

/**
 * Handles sending of suspension CAN message data (load cell and shock pot data)
 */
::HT_TASK::TaskResponse enqueue_suspension_CAN_data(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo); // NOLINT (capitalized CAN)

/**
 * Updates the coolant flow rate from the flowmeter pulses counted since the last run.
 */
::HT_TASK::TaskResponse run_sample_flowmeter_task(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

/**
 * Handles sending flowmeter CAN message data
 */
::HT_TASK::TaskResponse enqueue_flowmeter_CAN_data(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo); // NOLINT

/**
 * Handles sending controls info for drivebrain (latencies and stuff)
 */
::HT_TASK::TaskResponse enqueue_controls_CAN_data(const unsigned long& sysMicro, const HT_TASK::TaskInfo& taskInfo);

/**
 * Handles sending of coolant temperature data
 */
::HT_TASK::TaskResponse enqueue_coolant_temp_CAN_data(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo); // NOLINT (capitalized CAN)

/**
 * Enqueues VCR_FW_VERSION (git hash + main/master flag) on TELEM
 */
::HT_TASK::TaskResponse enqueueFirmwareVersionCANData(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo); // NOLINT (capitalized CAN)

/**
 * Enqueues all inverter CAN data. This will add all inverter data to the CAN queue, and then
 * the send_all_data task will empty the queue.
 */
::HT_TASK::TaskResponse enqueue_inverter_CAN_data(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo); // NOLINT (capitalized CAN)

/**
 * Enqueues all data needed for dashboard.
 */
::HT_TASK::TaskResponse enqueue_dashboard_CAN_data(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo); // NOLINT (capitalized CAN)

/**
 * Sends all CAN data from the TX buffers of the inverter, telem and rear aux CAN lines.
 */
::HT_TASK::TaskResponse clearCANBuffersTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo); // NOLINT (capitalized CAN)

/**
 * @brief Processes received CAN messages. The CAN receive interrupts only copy each frame into an RX ring buffer
 *        (inverter / telem / rear aux); this task decodes the buffered frames and hands them to the interfaces (recvSwitch).
 */
::HT_TASK::TaskResponse sampleCANTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo); // NOLINT (capitalized CAN)

/**
 * @brief Sends VCR's data over Ethernet. Builds the hytech_msgs_VCRData_s protobuf message and sends it to drivebrain and VCF.
 */
::HT_TASK::TaskResponse sendVCRDataETHTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

/**
 * @brief Receives VCF's data over Ethernet. Reads one hytech_msgs_VCFData_s packet per run, used for the VCF link status.
 */
::HT_TASK::TaskResponse receiveVCFDataETHTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

::HT_TASK::TaskResponse debug_print(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

/**
 * @brief Main vehicle update: gathers the latest data received from the other boards (inverters, VCF, ACU, drivebrain),
 *        handles the torque mode button, and ticks the vehicle state machine. Runs right after sampleCANTask.
 */
::HT_TASK::TaskResponse updateVehicleStateTask(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info);

/**
 * @brief Builds this tick's torque controller inputs from the VCF, drivebrain and inverter interfaces and the VCR ADC.
 */
TorqueControllerInputs_s buildControllerInputs(CANInterfaces_s& can_interfaces);


#endif /* VCR_INTERFACETASKS */
