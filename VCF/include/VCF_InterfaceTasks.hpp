#ifndef VCF_INTERFACETASKS
#define VCF_INTERFACETASKS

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
 * @brief Create instances of all interfaces and call necessary init methods
 */
void initializeAllInterfaces();

/**
 * @brief Task will command the ADCInterface to convert the last ADS7953 sweep and start the next one (all 16 channels)
 */
::HT_TASK::TaskResponse readADCTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

::HT_TASK::TaskResponse kickWatchdogTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

/**
 * The handle_send_VCF_ethernet_data task will send a protobuf message from VCF
 * to a destination port defined in EthernetAddressDefs. This function relies on
 * the VCF (sending) socket and vcf_data defined in VCFGlobals.h, and Ethernet
 * constants defined in EthernetAddressDefs.h.
 *
 */
HT_TASK::TaskResponse initSendAllETHDataTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);
HT_TASK::TaskResponse sendAllETHDataTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

HT_TASK::TaskResponse run_dash_GPIOs_task(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info); // NOLINT (capitalization of GPIOs)
HT_TASK::TaskResponse enqueueDashboardCANDataTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

/**
 * @brief Enqueues VCF_FW_VERSION (git hash + main/master flag) on the telem bus.
 */
HT_TASK::TaskResponse enqueueFirmwareVersionCANDataTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);
HT_TASK::TaskResponse enqueueFrontSuspensionCANDataTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

/**
 * @brief Enqueues EBS_DATA on the telem bus (moved from FDC). Only the EBS pressures are read on rev 4 VCF; the EBS status
 *        flags and solenoids have no VCF pins, so they are sent as 0.
 */
HT_TASK::TaskResponse enqueueEBSCANDataTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

/**
 * @brief Enqueues BRAKE_PRESSURE (FL + FR hydraulic brake pressure, raw counts) on the telem bus. VCR forwards it to RDC on
 *        REAR_AUX for the EBS brake check.
 */
HT_TASK::TaskResponse enqueueBrakePressureCANDataTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

/**
 * @brief Enqueues STRAIN_GAUGES_FRONT on the telem bus (moved from FDC). Sends the raw ADC counts, same as FDC did.
 */
HT_TASK::TaskResponse enqueueStrainGaugesCANDataTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

// this task attempts to send any data that is enqueued at 250hz. this will be the max rate that you can send over the CAN bus.
// you dont have to enqeue at this rate, but this allows us to have 2 layers of rate limiting on CAN sending
HT_TASK::TaskResponse clearCANBuffersTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo); // NOLINT (capitalization of CAN)

/**
 * @brief Processes received CAN messages. The CAN receive interrupt only copies each frame into an RX ring buffer
 *        (telem / front aux); this task decodes the buffered frames and hands them to the interfaces (vcf_recv_switch).
 */
HT_TASK::TaskResponse sampleCANTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo); // NOLINT (capitalization of CAN)

HT_TASK::TaskResponse debugPrints(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

#endif
