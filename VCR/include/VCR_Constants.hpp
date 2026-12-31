#ifndef VCR_CONSTANTS_HPP
#define VCR_CONSTANTS_HPP

/* External Includes */
#include "SharedFirmwareTypes.h"

#include <array>

using pin = uint8_t;
using time_us = uint32_t;


namespace PinAssignments
{
    /* ---------- Misc. ---------- */
    constexpr pin BRAKELIGHT_CONTROL_PIN = 3;
    constexpr pin DSMS_ENABLE_PIN = 19;
    constexpr pin INVERTER_ENABLE_PIN = 28; // called INV_INPUT_MCU on schematic

    /* ---------- ADC (ADS7953, SPI0) ---------- */
    constexpr pin ADC_CS = 27;
    constexpr pin ADC_MOSI = 11;
    constexpr pin ADC_MISO = 12;
    constexpr pin ADC_SCK = 13;

    /* ---------- Teensy reads ---------- */
    constexpr pin TEENSY_SHDN_VCR_OK_SENSE_PIN = 38;
    constexpr pin TEENSY_BMS_OK_SENSE_PIN = 39;
    constexpr pin TEENSY_IMD_OK_SENSE_PIN = 40;
    constexpr pin TEENSY_BSPD_OK_SENSE_PIN = 41;
    constexpr pin TEENSY_COOLANT_MASS_FLOWRATE_PIN = 2;
    constexpr pin TEENSY_THERMISTOR_3_PIN = 20;         

    /* ---------- Watchdog ---------- */
    constexpr pin WATCHDOG_PIN = 26;
    constexpr pin SOFTWARE_OK_PIN = 17; // Watchdog's !RESET pin

} // namespace PinAssignments

namespace VCRInterfaces
{
    constexpr int ANALOG_RESOLUTION = 12;

    /* ---------- ADC Interface ---------- */
    // ADS7953 (SPI0)
    constexpr int ADC_SPI_SPEED = 4'000'000; // ADS7953 max SCLK is 20 MHz

    // ADS7953 channels
    constexpr uint8_t ADC_CHANNEL_INV_COOLANT_1 = 0;
    constexpr uint8_t ADC_CHANNEL_INV_COOLANT_2 = 1;
    constexpr uint8_t ADC_CHANNEL_MOTOR_COOLANT_1 = 2;
    constexpr uint8_t ADC_CHANNEL_MOTOR_COOLANT_2 = 3;
    constexpr uint8_t ADC_CHANNEL_RL_LOAD_CELL = 4;
    constexpr uint8_t ADC_CHANNEL_RL_SUS_POT = 5;
    constexpr uint8_t ADC_CHANNEL_RR_SUS_POT = 6;
    constexpr uint8_t ADC_CHANNEL_RR_LOAD_CELL = 7;
    constexpr uint8_t ADC_CHANNEL_SHDN_L = 8;
    constexpr uint8_t ADC_CHANNEL_SHDN_K = 9;
    constexpr uint8_t ADC_CHANNEL_SHDN_J = 10;
    constexpr uint8_t ADC_CHANNEL_SHDN_I = 11;
    constexpr uint8_t ADC_CHANNEL_SHDN_H = 12;
    constexpr uint8_t ADC_CHANNEL_THERMISTOR_0 = 13;
    constexpr uint8_t ADC_CHANNEL_THERMISTOR_1 = 14;
    constexpr uint8_t ADC_CHANNEL_THERMISTOR_2 = 15;

    // TODO: calibrate Teensy reads (raw analogRead counts, 0 - 3.3 V)
    constexpr float TEENSY_SHDN_VCR_OK_SENSE_SCALE = 1.0f;
    constexpr float TEENSY_SHDN_VCR_OK_SENSE_OFFSET = 0.0f;
    constexpr float TEENSY_BMS_OK_SENSE_SCALE = 1.0f;
    constexpr float TEENSY_BMS_OK_SENSE_OFFSET = 0.0f;
    constexpr float TEENSY_IMD_OK_SENSE_SCALE = 1.0f;
    constexpr float TEENSY_IMD_OK_SENSE_OFFSET = 0.0f;
    constexpr float TEENSY_BSPD_OK_SENSE_SCALE = 1.0f;
    constexpr float TEENSY_BSPD_OK_SENSE_OFFSET = 0.0f;
    constexpr float TEENSY_THERMISTOR_3_SCALE = 1.0f;
    constexpr float TEENSY_THERMISTOR_3_OFFSET = 0.0f;

    // ADS7953 scales / offsets. 1 LSB = 1.22 mV (0 - 5 V range).
    // TODO: calibrate coolant temps
    constexpr float INV_COOLANT_SCALE = 1.0f;
    constexpr float INV_COOLANT_OFFSET = 0.0f;
    constexpr float MOTOR_COOLANT_SCALE = 1.0f;
    constexpr float MOTOR_COOLANT_OFFSET = 0.0f;

    constexpr float LOADCELL_IIR_FILTER_ALPHA = 0.01f;
    constexpr float LBS_TO_NEWTONS = 4.4482216153;
    constexpr float RL_LOADCELL_SCALE = 1.0;
    constexpr float RL_LOADCELL_OFFSET = 0.0;
    constexpr float RR_LOADCELL_SCALE = 1.0;
    constexpr float RR_LOADCELL_OFFSET = 0;

    // Calibrated values measured from bolt to bolt
    // TODO: re-check, these were calibrated on the MCP3208 (3.3 V / 4096 per count)
    constexpr float RL_SUS_POT_SCALE = 0.01459;
    constexpr float RL_SUS_POT_OFFSET = 148.5;
    constexpr float RR_SUS_POT_SCALE = 0.01337;
    constexpr float RR_SUS_POT_OFFSET = 152.5;

    // TODO: calibrate SHDN senses (divider ratio for H - L)
    constexpr float SHDN_SCALE = 1.0f;
    constexpr float SHDN_OFFSET = 0.0f;

    // TODO: Figure out values
    constexpr float THERMISTOR_SCALE = 1.0f;
    constexpr float THERMISTOR_OFFSET = 0.0f;

    // Thermistor raw -> deg C: offset + scale * ln(raw)
    constexpr float COOLANT_TEMP_SCALE = -31.3;
    constexpr float COOLANT_TEMP_OFFSET = 242;
    constexpr float TEST_TEMP_SCALE = -46.8;
    constexpr float TEST_TEMP_OFFSET = 386;


    /* ---------- Watchdog Interface ---------- */
    // NOTE: Consider moving hearbeat's into their respective interfaces
    constexpr unsigned long VCF_PEDALS_MAX_HEARTBEAT_MS = 50UL; // 20ms at 60mph is about 0.5 meters
    constexpr uint64_t ACU_ACU_OK_MAX_HEARTBEAT_MS = 500;

    /* --------- RSS Constants ---------- */
    constexpr uint8_t RSS_NODE_ID = 2;
} // namespace VCRInterfaces

namespace VCRSystems
{
    constexpr int INVERTER_MINIMUM_HV_VOLTAGE = 60;
    constexpr unsigned long MAX_ALLOWED_DB_LATENCY_MS = 40; // milliseconds
} // namespace VCRSystems

namespace VCRConstants
{
    /* ---------- Task Priorities & Periods ---------- */

    constexpr uint8_t WATCHDOG_PRIORITY = 1;
    constexpr time_us WATCHDOG_KICK_PERIOD_US = 10000; // 10 000 us = 100 Hz

    // Same 10 kHz period; the lower priority number runs first each cycle, so CAN messages are processed right before the
    // vehicle state update that uses them.
    constexpr uint8_t SAMPLE_CAN_PRIORITY = 2;
    constexpr time_us SAMPLE_CAN_PERIOD_US = 100; // 100 us = 10 kHz

    constexpr uint8_t UPDATE_VEHICLE_STATE_PRIORITY = 3;
    constexpr time_us UPDATE_VEHICLE_STATE_PERIOD_US = 100; // 100 us = 10 kHz

    constexpr uint8_t SEND_CAN_PRIORITY = 4;
    constexpr time_us SEND_CAN_PERIOD_US = 1000; // 1 000 us = 1 000 Hz

    constexpr uint8_t AMS_PRIORITY = 5;
    constexpr time_us AMS_UPDATE_PERIOD_US = 5000; // 5 000 us = 200 Hz

    constexpr uint8_t BUZZER_PRIORITY = 6;
    constexpr time_us UPDATE_BUZZER_CONTROLLER_PERIOD_US = 100000; // 100 000 us = 10 Hz

    constexpr uint8_t SUSPENSION_PRIORITY = 7;
    constexpr time_us SUSPENSION_CAN_PERIOD_US = 4000; // 4 000 us = 250 Hz

    constexpr uint8_t INVERTER_SEND_PRIORITY = 8;
    constexpr time_us INVERTER_SEND_PERIOD_US = 5000; // 5 000 us = 200 Hz

    constexpr uint8_t ETHERNET_SEND_PRIORITY = 9;
    constexpr time_us ETHERNET_SEND_PERIOD_US = 100000; // 100 000 us = 10 Hz

    constexpr time_us ADC_PRIORITY = 10;
    constexpr time_us ADC_SAMPLE_PERIOD_US = 250; // 250 us = 4 kHz

    constexpr time_us CONTROLS_PRIORITY = 11;
    constexpr time_us CONTROLS_CAN_PERIOD_US = 4000; // 4 000 us = 250 Hz

    constexpr uint8_t COOLANT_TEMP_SEND_PRIORITY = 12;
    constexpr time_us COOLANT_TEMP_SEND_PERIOD_US = 100000; // 100 000 us = 10 Hz

    constexpr uint8_t DASHBOARD_SEND_PRIORITY = 13;
    constexpr time_us DASHBOARD_SEND_PERIOD_US = 200000; // 200 000 us = 5 Hz

    constexpr uint8_t UPDATE_BRAKELIGHT_PRIORITY = 14;
    constexpr time_us UPDATE_BRAKELIGHT_PERIOD_US = 50000; // 50 000 us = 20 Hz

    constexpr uint8_t TEENSY_ADC_PRIORITY = 15;
    constexpr time_us TEENSY_ADC_SAMPLE_PERIOD_US = 10000; // 10 000 us = 100 Hz

    constexpr uint8_t ETHERNET_RECEIVE_PRIORITY = 16;
    constexpr time_us ETHERNET_RECEIVE_PERIOD_US = 10000; // 10 000 us = 100 Hz, faster than VCF sends so packets do not queue up

    constexpr uint8_t FW_VERSION_CAN_PRIORITY = 18;
    constexpr time_us FW_VERSION_CAN_PERIOD_US = 1000000; // 1 000 000 us = 1 Hz

    constexpr uint8_t FLOWMETER_SAMPLE_PRIORITY = 19;
    constexpr time_us FLOWMETER_SAMPLE_PERIOD_US = 50000; // 50 000 us = 20 Hz

    constexpr uint8_t FLOWMETER_SEND_PRIORITY = 20;
    constexpr time_us FLOWMETER_SEND_PERIOD_US = 100000; // 100 000 us = 10 Hz

    constexpr uint8_t DEBUG_PRIORITY = 50;
    constexpr time_us DEBUG_PERIOD_US = 10000; // 10 000 us = 2 Hz


    /* --------- CAN Constants ---------- */
    constexpr uint32_t TELEM_CAN_BAUDRATE = 1'000'000;         // 1 000 000 = 1 Mbit/s nominal (arbitration) bitrate
    constexpr uint32_t TELEM_CAN_FD_DATA_BAUDRATE = 5'000'000; // 5 000 000 = 5 Mbit/s data-phase bitrate, must match VCF
    constexpr uint32_t TELEM_CAN_FD_PROPDELAY_NS = 190;        // transceiver + bus propagation delay, same as VCF
    constexpr uint32_t TELEM_CAN_FD_BUS_LENGTH_M = 1;          // TODO: set to the real TELEM bus length (same as VCF)
    constexpr uint32_t TELEM_CAN_FD_SAMPLE_POINT_PERCENT = 75;
    constexpr uint32_t RAUX_CAN_BAUDRATE = 1000000; // CTRE Kraken runs CAN 2.0B at 1 Mbit/s
    constexpr uint32_t INVERTER_CAN_BAUDRATE = 500000;
} // namespace VCRConstants
#endif /* VCR_CONSTANTS */
