#ifndef RDC_CONSTANTS_HPP
#define RDC_CONSTANTS_HPP

/* External Includes */
#include "SharedFirmwareTypes.h"

using pin = uint8_t;
using time_us = uint32_t;

namespace PinAssignments
{
    constexpr pin MCU_ID_PIN = 21;

    /* ---------- Watchdog ---------- */
    constexpr pin WATCHDOG_IN_PIN = 15;
    constexpr pin DS_SENSORS_OK_PIN = 14; // watchdog !MR pin

    /* ---------- DSSI --------- */
    constexpr pin TEENSY_DSSI_YELLOW = 3;
    constexpr pin TEENSY_DSSI_BLUE = 4;

    /* ---------- ADC ---------- */
    constexpr pin SHDN_DS_OK_PIN = 16;
    constexpr pin DS_SHDN_M_PIN = 17;
    constexpr pin SHDN_M_PIN = 18;
    constexpr pin SHDN_N_PIN = 19;
    constexpr pin SHDN_L_PIN = 20;

    constexpr pin STRAIN_GAUGE_1_PIN = 18;
    constexpr pin STRAIN_GAUGE_2_PIN = 17;
    constexpr pin STRAIN_GAUGE_3_PIN = 16;
    constexpr pin STRAIN_GAUGE_4_PIN = 15;
    constexpr pin STRAIN_GAUGE_5_PIN = 14;
} // namespace PinAssignments

namespace RDCInterfaces
{
    constexpr int SERIAL_BAUDRATE = 115200;

    /* ---------- ADC Interface ---------- */
    // (3.3 / 4095) * (1000 / 0.0127) = 63.4536067
    // based on 12.7mV change in value per 1kN of compression -- for lower A arm
    // (3.3 / 4095) * (1000 / 0.016) = 50.3663003
    // based on 16mV change in value per 1kN of compression -- for upper A arm and toe rod
    constexpr float STRAIN_GAUGE_1_SCALE = 63.4536067;
    constexpr float STRAIN_GAUGE_2_SCALE = 63.4536067;
    constexpr float STRAIN_GAUGE_3_SCALE = 50.3663003;
    constexpr float STRAIN_GAUGE_4_SCALE = 50.3663003;
    constexpr float STRAIN_GAUGE_5_SCALE = 50.3663003;

    // 0 - (2.62 * 1000 / 0.0127) = -206299.213
    // based on 2.62V = zero load, and calculated newtons / V slope -- for lower A arm
    // 0 - (2.62 * 1000 / 0.016) = -163750.0
    // based on 2.62V = zero load, and calculated newtons / V slope -- for upper A arm and toe
    constexpr float STRAIN_GAUGE_1_OFFSET = -206299.213;
    constexpr float STRAIN_GAUGE_2_OFFSET = -206299.213;
    constexpr float STRAIN_GAUGE_3_OFFSET = -163750.0;
    constexpr float STRAIN_GAUGE_4_OFFSET = -163750.0;
    constexpr float STRAIN_GAUGE_5_OFFSET = -163750.0;

    /* ---------- FDC Interface ---------- */
    constexpr uint16_t EBS_HEARTBEAT_TIMEOUT_MS = 1000; // 1000 ms = 1 second

    /* ---------- RSS Interface ---------- */
    constexpr uint8_t RSS_NODE_ID = 0x11;
} // namespace RDCInterfaces

namespace RDCSystems
{
    /* ---------- Driverless System ---------- */
    constexpr uint16_t STARTUP_WATCHDOG_CHECK_DELAY_MS = 3000; // 3000 ms = 3 seconds

    constexpr uint8_t EBS_AIR_PRESSURE_THRESHOLD_PSI = 60;
    constexpr uint8_t BRAKE_FLUID_PRESSURE_THRESHOLD_PSI = 100;

    constexpr uint16_t SINGLE_SOLENOID_VALIDATION_DELAY_MS = 3000; // 3000 ms = 3 seconds

    /* ---------- Watchdog System ---------- */
    constexpr uint16_t WATCHDOG_TIMEOUT_MS = 10; // 10 ms
} // namespace RDCSystems

namespace RDCConstants
{
    /* ---------- Task Priorities & Periods ---------- */
    constexpr uint8_t KICK_WATCHDOG_PRIORITY = 1;
    constexpr time_us KICK_WATCHDOG_PERIOD_US = 10000; // 10 000 us = 100 Hz

    constexpr uint8_t SAMPLE_CAN_PRIORITY = 2;
    constexpr time_us SAMPLE_CAN_PERIOD_US = 5000; // 5 000 us = 200 Hz

    constexpr uint8_t READ_ADC_PRIORITY = 3;
    constexpr time_us READ_ADC_PERIOD_US = 5000; // 5 000 us = 200 Hz

    constexpr uint8_t TICK_STATE_MACHINE_PRIORITY = 4;
    constexpr time_us TICK_STATE_MACHINE_PERIOD_US = 5000; // 5 000 us = 200 Hz

    constexpr uint8_t SEND_CAN_PRIORITY = 5;
    constexpr time_us SEND_CAN_PERIOD_US = 10000; // 10 000 us = 100 Hz

    constexpr uint8_t ENQUEUE_DRIVERLESS_STATUS_PRIORITY = 6;
    constexpr time_us ENQUEUE_DRIVERLESS_STATUS_PERIOD_US = 50000; // 50 000 us = 20 Hz

    constexpr uint8_t ENQUEUE_RSS_OPERATING_MODE_PRIORITY = 7;
    constexpr time_us ENQUEUE_RSS_OPERATING_MODE_PERIOD_US = 50000; // 50 000 us = 20 Hz

    constexpr uint8_t ENQUEUE_STRAIN_GAUGE_DATA_PRIORITY = 8;
    constexpr time_us ENQUEUE_STRAIN_GAUGE_DATA_PERIOD_US = 10000; // 10 000 us = 100 Hz

    constexpr uint8_t FW_VERSION_CAN_PRIORITY = 9;
    constexpr time_us FW_VERSION_CAN_PERIOD_US = 1000000; // 1 000 000 us = 1 Hz

    constexpr uint8_t DEBUG_PRINT_PRIORITY = 50;
    constexpr time_us DEBUG_PRINT_PERIOD_US = 100000; // 100 000 us = 10 Hz

    /* --------- CAN Constants ---------- */
    constexpr uint32_t TELEM_CAN_BAUDRATE = 1'000'000;         // 1 000 000 = 1 Mbit/s nominal (arbitration) bitrate
    constexpr uint32_t TELEM_CAN_FD_DATA_BAUDRATE = 5'000'000; // 5 000 000 = 5 Mbit/s data-phase bitrate, must match VCF / VCR
    constexpr uint32_t TELEM_CAN_FD_PROPDELAY_NS = 190;        // transceiver + bus propagation delay, same as VCF / VCR
    constexpr uint32_t TELEM_CAN_FD_BUS_LENGTH_M = 1;          // TODO: set to the real TELEM bus length (same on every TELEM board)
    constexpr uint32_t TELEM_CAN_FD_SAMPLE_POINT_PERCENT = 75;

    constexpr uint32_t DV_CAN_BAUDRATE = 1'000'000; // RSS, drivebrain and PDB
} // namespace RDCConstants

#endif /* RDC_CONSTANTS_HPP */
