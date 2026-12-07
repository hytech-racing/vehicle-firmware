#ifndef RDC_CONSTANTS
#define RDC_CONSTANTS

/* External Includes */
#include "SharedFirmwareTypes.h"

using time_us = uint32_t;
namespace RDCConstants
{
    /* ---------- Task Priorities & Periods ---------- */
    const int SERIAL_BAUDRATE = 115200;

    constexpr uint8_t SEND_CAN_PRIORITY = 5;
    constexpr time_us SEND_CAN_PERIOD_US = 10000; // 10000 us = 100 HZ

    constexpr uint8_t ENQUEUE_FDC_CONTROL_PRIORITY = 10;
    constexpr time_us ENQUEUE_FDC_CONTROL_PERIOD_US = 50000; // 50000 us = 20 HZ

    constexpr uint8_t ENQUEUE_RSS_OPERATING_MODE_PRIORITY = 10;
    constexpr time_us ENQUEUE_RSS_OPERATING_MODE_PERIOD_US = 50000; // 50000 us = 20 HZ

    constexpr uint8_t KICK_WATCHDOG_PRIORITY = 0;
    constexpr time_us KICK_WATCHDOG_PERIOD_US = 10000; // 10000 us = 100 HZ

    constexpr uint8_t TICK_STATE_MACHINE_PRIORITY = 1;
    constexpr time_us TICK_STATE_MACHINE_PERIOD_US = 5000; // 5000 us = 200 HZ

    constexpr uint8_t SET_DSSI_PRIORITY = 20;
    constexpr time_us SET_DSSI_PERIOD_US = 100000; // 100000 us = 10 HZ

    constexpr uint8_t COLLECT_ASYNC_DATA_PRIORITY = 4;
    constexpr time_us COLLECT_ASYNC_DATA_PERIOD_US = 5000; // 5000 us = 200 HZ

    constexpr uint8_t DEBUG_PRINT_PRIORITY = 100;
    constexpr time_us DEBUG_PRINT_PERIOD_US = 100000; // 100000 us = 10 HZ
    /* --------- CAN Constants ---------- */
    constexpr uint32_t DRIVERLESS_CAN_BAUDRATE = 1000000;

    /* ---------- EBS Constants ---------- */
    constexpr uint16_t EBS_HEARTBEAT_TIMEOUT_MS = 1000;        // 1000ms = 1 second
    constexpr uint16_t STARTUP_WATCHDOG_CHECK_DELAY_MS = 3000; // 3000ms = 3 seconds

    constexpr uint8_t EBS_AIR_PRESSURE_THRESHOLD_PSI = 60;
    constexpr uint8_t BRAKE_FLUID_PRESSURE_THRESHOLD_PSI = 100;

    constexpr uint16_t SOLENOID_VALIDATION_TIMEOUT_MS = 10000; // Maximum wait for each step of the solenoid check.
    constexpr uint16_t BRAKE_CHECK_HOLD_MS = 250;              // How long the valve feedback and brake pressure must agree during each check.
    constexpr uint16_t BOTH_SOLENOIDS_ON_HOLD_MS = 500;        // How long both solenoids must report on before the next check.
    constexpr uint16_t EBS_FEEDBACK_TIMEOUT_MS = 2000;         // How long the EBS and brake feedback can be trusted for.
    constexpr uint16_t VEHICLE_STATE_TIMEOUT_MS = 250;         // How long the VCR Vehicle State is trustworthy before it's treated as inactive.

    /* --------- RSS Constants ---------- */
    constexpr uint8_t RSS_NODE_ID = 0x11;

    /* ---------- Watchdog Constants ---------- */
    constexpr uint16_t WATCHDOG_TIMEOUT_MS = 10; // 10ms = 10 HZ
} // namespace RDCConstants

namespace PinAssignments
{
    constexpr uint8_t WATCHDOG_PIN = 20;
    constexpr uint8_t DS_SENSORS_OK_PIN = 12;
    constexpr uint8_t DSSI_PIN_YELLOW = 9;
    constexpr uint8_t DSSI_PIN_BLUE = 8;
} // namespace PinAssignments
#endif
