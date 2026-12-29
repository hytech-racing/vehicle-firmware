#ifndef VCF_INTERFACE_TASKS_HPP
#define VCF_INTERFACE_TASKS_HPP

#include "VCF_Constants.hpp"

/* External Includes */
#include "CANInterface.h"

#include <ht_task.hpp>

/* Local Interface Includes */
#include "ACUInterface.hpp"
#include "ADCInterface.hpp"
#include "DashboardInterface.hpp"
#include "FirmwareVersionCAN.hpp"
#include "NeopixelInterface.hpp"
#include "OrbisInterface.hpp"
#include "SystemTimeInterface.h"
#include "VCFCANInterfaceImpl.hpp"
#include "VCFEthernetInterface.hpp"
#include "VCFIRTempInterface.hpp"
#include "VCRInterface.hpp"
#include "WatchdogInterface.hpp"

/* Local System Includes */
#include "NeopixelController.hpp"


/**
 * @brief Creates every interface singleton and calls its init method if there is one.
 */
void initializeAllInterfaces();

/**
 * @brief Samples all of VCF's analog inputs. Converts the last ADS7953 sweep and starts the next one (all 16 channels, non-blocking),
 *        reads the Teensy-pin analog signals, updates the IIR-filtered load cell values, and samples the Orbis digital steering encoder.
 */
::HT_TASK::TaskResponse readADCTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

/**
 * @brief Kicks the external watchdog. Toggles the watchdog pin once every kick interval.
 */
::HT_TASK::TaskResponse kickWatchdogTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

/**
 * @brief Sends VCF's data to VCR over Ethernet. Builds the hytech_msgs_VCFData_s protobuf message and sends it to the VCF data port.
 */
HT_TASK::TaskResponse sendEthernetDataTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

/**
 * @brief Receives VCR's data over Ethernet. Reads one hytech_msgs_VCRData_s packet per run, used for the VCR link status.
 */
HT_TASK::TaskResponse receiveEthernetDataTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

/**
 * @brief TODO
 */
HT_TASK::TaskResponse run_dash_GPIOs_task(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info); // NOLINT (capitalization of GPIOs)

/**
 * @brief Packs VCF_DATA (CAN FD, 64 bytes) and puts it in the TELEM TX buffer.
 */
HT_TASK::TaskResponse enqueueVCFDataCANTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

/**
 * @brief Sends everything in the TELEM and FRONT_AUX TX buffers. Enqueue tasks only fill the buffers, so this task
 *        sets the max rate at which VCF can put frames on the buses.
 */
HT_TASK::TaskResponse clearCANBuffersTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

/**
 * @brief Processes received CAN messages. The CAN receive interrupts only copy each frame into an RX ring buffer;
 *        this task drains both TELEM and FAUX buffers and hands each frame to the interfaces that decode it.
 */
HT_TASK::TaskResponse sampleCANTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

HT_TASK::TaskResponse debugPrints(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

#endif
