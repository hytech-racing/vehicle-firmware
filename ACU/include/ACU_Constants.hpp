#ifndef ACU_CONSTANTS
#define ACU_CONSTANTS

/* External Includes */
#include "SharedFirmwareTypes.h"

using pin = uint8_t;
using time_us = uint32_t;


namespace ACUInterfaces
{
    /* General Interface Constants */
    const uint8_t ANALOG_READ_RESOLUTION = 12;
    const uint32_t SERIAL_BAUDRATE = 115200;

    // MAX114X
    constexpr pin SPI0_NOT_SHDN_PIN = 9;
    constexpr pin SPI0_CS_PIN = 10;
    constexpr pin SPI0_MOSI_PIN = 11;
    constexpr pin SPI0_MISO_PIN = 12;
    constexpr pin SPI0_CLK_PIN = 13;
    constexpr uint32_t ADC0_SPEED = 1000000; // 1 MHz

    /* ADC Versions*/
    /* Channels on ADC */
    constexpr int TS_CHECK_OUT_FILTERED_CHANNEL = 0;
    constexpr int TS_VOLTAGE_SENSE_CHANNEL = 1;
    constexpr int PACK_VOLTAGE_SENSE_CHANNEL = 2;
    constexpr int CURRENT_SHUNT_OUT_CHANNEL = 3;
    constexpr int SHUNT_CURRENT_P_CHANNEL = 4;
    constexpr int SHUNT_CURRENT_N_CHANNEL = 5;
    constexpr int TS_OUT_FILTERED_CHANNEL = 6;
    constexpr int PACK_OUT_FILTERED_CHANNEL = 7;

    /* SCALE/OFFSETS on ADC */
    /// TODO: check these again
    const float TS_CHECK_OUT_FILTERED_SCALE = 0.0656553030302;
    const float TS_VOLTAGE_SENSE_SCALE = 0.0656553030302;
    const float PACK_VOLTAGE_SENSE_SCALE = 0.0410345643939;
    const float CURRENT_SHUNT_OUT_SCALE = 0.03125;
    const float SHUNT_CURRENT_P_SCALE = 0.00025;
    const float SHUNT_CURRENT_N_SCALE = 0.00025;
    const float TS_OUT_FILTERED_SCALE = 0.0547254764211;
    const float PACK_OUT_FILTERED_SCALE = 0.0547254764211;
    const float TS_CHECK_OUT_FILTERED_OFFSET = 0;
    const float TS_VOLTAGE_SENSE_OFFSET = 0;
    const float PACK_VOLTAGE_SENSE_OFFSET = 0;
    const float CURRENT_SHUNT_OUT_OFFSET = -250;
    const float SHUNT_CURRENT_P_OFFSET = 0;
    const float SHUNT_CURRENT_N_OFFSET = 0;
    const float TS_OUT_FILTERED_OFFSET = 0;
    const float PACK_OUT_FILTERED_OFFSET = 0;

    // all pins here for now, will move to right area after
    constexpr const size_t SWITCH_DELAY_MCU = 2;
    constexpr const size_t PRECHARGE_HW_SENSE_PIN = 3;
    constexpr const size_t HV_VOLTS_OK_SENSE_PIN = 4;
    constexpr const size_t PACK_UV_OK_SENSE_PIN = 5;
    constexpr const size_t BSPD_SIG_MISSING_SENSE_PIN = 6;
    constexpr const size_t TS_UNDER_95_SENSE_PIN = 7;
    constexpr const size_t PRECHARGE_SENSE_PIN = 8;

    constexpr const size_t TS_UNDER_90_SENSE_PIN = 28;
    constexpr const size_t MAIN_AIR_PLUS_SENSE_PIN = 29;
    constexpr const size_t LAMP_CHECK_PIN = 32;
    constexpr const size_t WELD_CHECK_DRIVER_PIN = 37;
    constexpr const size_t IMD_OK_SENSE_PIN = 36;
    constexpr const size_t BMS_OK_3V3_PIN = 35;
    constexpr const size_t SOFTWARE_OK_PIN;
    constexpr const size_t WATCHDOG_IN_PIN = 33;

    constexpr const size_t MCU_ID_SENSE_PIN = 21;
    constexpr const size_t SHDN_V_SENSE_PIN = 20;
    constexpr const size_t SHDN_T_SENSE_PIN = 19;
    constexpr const size_t ADC_SSTRB_PIN = 18;
    constexpr const size_t MAIN_24V_SENSE_PIN = 16;
    constexpr const size_t BSPD_CURRENT_HIGH_SENSE_PIN = 15;
    constexpr const size_t NOT_FAULTED_STATE_PIN = 41;
    constexpr const size_t BSPD_REFERENCE_SENSE_PIN = 40;
    constexpr const size_t BSPD_CURRENT_SENSE_PIN = 39;
    constexpr const size_t SWITCH_FAULT_PIN = 25;
    constexpr const size_t PRECHARGE_DELAY_OUT_SENSE_PIN = 24;

    /* Analog conversion factors (just the resistor dividers) */
    constexpr const float SHUTDOWN_CONV_FACTOR = 0.106699751861;        // voltage divider -> 4.3k / (4.3k + 36k)
    constexpr const float GLV_CONV_FACTOR = 0.106699751861;             // voltage divider -> 4.3k / (4.3k + 36k)
    constexpr const float PRECHARGE_CONV_FACTOR = 0.6623F;              // voltage divider -> 10k / (5.1k + 10k)
    constexpr const float BSPD_CURRENT_CONV_FACTOR = 0.641025641026;    // voltage divider -> 10k / (5.6k + 10 K)
    constexpr const float PACK_AND_TS_OUT_CONV_FACTOR = 0.00482F;
    constexpr const float SHDN_OUT_CONV_FACTOR = 0.11545F;
    constexpr const float STD_5V_3V3_CONVERSION_FACTOR = 0.641F;

    constexpr const float BIT_RESOLUTION = 4096.0F;
} // namespace ACUInterfaces

namespace ACUSystems
{
    constexpr const volt MIN_DISCHARGE_VOLTAGE_THRESH = 3.8F; // Minimum voltage for a cell to be discharged
    constexpr const volt CELL_OVERVOLTAGE_THRESH = 4.2;       // Cell overvoltage threshold in Volts
    constexpr const volt CELL_UNDERVOLTAGE_THRESH = 3.05;     // Cell undervoltage threshold in Volts
    constexpr const volt MIN_PACK_TOTAL_VOLTAGE = 420.0;
    constexpr const celsius CHARGING_OT_THRESH = 60.0;
    constexpr const celsius RUNNING_OT_THRESH = 60.0;
    constexpr const volt VOLTAGE_DIFF_TO_INIT_CB = 0.02; // differential with lowest cell voltage to enable cell balancing for a cell
    constexpr const celsius BALANCE_TEMP_LIMIT_C = 50.0;
    constexpr const celsius BALANCE_ENABLE_TEMP_THRESH_C = 35.0;
    constexpr const volt TS_ISOLATION_VOLTAGE = 100;
} // namespace ACUSystems

namespace ACUConstants
{
    constexpr size_t NUM_CELLS = 140;
    constexpr size_t NUM_CHIPS = 10;
    constexpr size_t NUM_CELL_TEMPS = 70;
    constexpr size_t NUM_CHIP_SELECTS = 2;

    const float VALID_SHDN_OUT_MIN_VOLTAGE_THRESHOLD = 12.0F;
    const uint32_t MIN_ALLOWED_INVALID_SHDN_OUT_MS = 10; // 10 ms -- requies 100 Hz samp freq.

    // Initialize chip_select, chip_select_per_chip, and address
    constexpr std::array<int, NUM_CHIP_SELECTS> CS = {36, 38};
    constexpr std::array<int, NUM_CHIPS> CS_PER_CHIP = {36, 36, 36, 36, 36, 36, 38, 38, 38, 38, 38, 38};
    constexpr std::array<int, NUM_CHIPS> ADDR = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11}; // only for addressable bms chips

    /* Task Times */
    constexpr uint8_t IDLE_SAMPLE_PRIORITY = 0;
    constexpr time_us IDLE_SAMPLE_PERIOD_US = 1000UL; // 1 000 us = 1000 Hz

    constexpr uint8_t WATCHDOG_PRIORITY = 1;
    constexpr time_us KICK_WATCHDOG_PERIOD_US = 4000UL; // 10 000 us = 100 Hz

    constexpr uint8_t SAMPLE_BMS_PRIORITY = 2;
    constexpr time_us SAMPLE_BMS_PERIOD_US = 2500UL; // 5 000 us = 200 Hz (since we are reading by group)

    constexpr uint8_t ACU_OK_CAN_PRIORITY = 3;
    constexpr time_us ACU_OK_CAN_PERIOD_US = 50000UL; // 50 000 us = 20 Hz

    constexpr uint8_t CORE_DATA_ETHERNET_PRIORITY = 4;
    constexpr time_us CORE_DATA_ETHERNET_PERIOD_US = 8000UL; // 8 000 us = 125 Hz

    constexpr uint8_t ALL_DATA_ETHERNET_PRIORITY = 5;
    constexpr time_us ALL_DATA_ETHERNET_PERIOD_US = 100000UL; // 100 000 us = 10 Hz

    constexpr uint8_t EM_MEASUREMENT_SEND_PRIORITY = 6;
    constexpr time_us EM_MEASUREMENT_SEND_PERIOD_US = 4000UL; // 4 000 us = 250 Hz

    constexpr uint8_t RECV_CAN_PRIORITY = 7;
    constexpr time_us RECV_CAN_PERIOD_US = 50000UL; // 50 000 us = 20 Hz

    constexpr uint8_t SEND_CAN_PRIORITY = 8;
    constexpr time_us SEND_CAN_PERIOD_US = 4000UL; // 40 000 us = 250 Hz

    constexpr uint8_t TICK_SM_PRIORITY = 9;
    constexpr time_us TICK_SM_PERIOD_US = 1000UL; // 1 000 us = 1000 Hz

    constexpr uint8_t EVAL_ACC_PRIORITY = 10;
    constexpr time_us EVAL_ACC_PERIOD_US = 20000UL; // 20 000 us = 50 Hz (problem for soc if this is running faster than voltage)

    constexpr uint8_t SAMPLE_ADC_PRIORITY = 11;
    constexpr time_us SAMPLE_ADC_PERIOD_US = 1000UL; // 1 000 us = 1000 Hz

    constexpr uint8_t CCU_SEND_A_PRIORITY = 12;
    constexpr time_us CCU_SEND_A_PERIOD_US = 100000UL; // 100 000 us = 10 Hz

    constexpr uint8_t CCU_SEND_B_PRIORITY = 13;
    constexpr time_us CCU_SEND_B_PERIOD_US = 100000UL; // 100 000 us = 10 Hz

    constexpr uint8_t CCU_SEND_PRIORITY = 14;
    constexpr time_us CCU_SEND_PERIOD_US = 100000UL; // 100 000 us = 10 Hz

    constexpr uint8_t WRITE_CELL_BALANCE_PRIORITY = 15;
    constexpr time_us WRITE_CELL_BALANCE_PERIOD_US = 100000UL; // 100 000 us = 10 Hz

    constexpr uint8_t FW_VERSION_CAN_PRIORITY = 17;
    constexpr time_us FW_VERSION_CAN_PERIOD_US = 1000000UL; // 1 000 000 us = 1 Hz

    constexpr uint8_t DATA_LOG_PRIORITY = 18;
    constexpr time_us DATA_LOG_PERIOD_US = 500000UL; // 500 000 us = 2 Hz

    constexpr uint8_t SOH_PERSIST_PRIORITY = 19;
    constexpr time_us SOH_PERSIST_PERIOD_US = 1000000UL; // 1 000 000 us = 1 Hz

    constexpr uint8_t DEBUG_PRINT_PRIORITY = 20;
    constexpr time_us DEBUG_PRINT_PERIOD_US = 2000000UL; // 250000UL; // 250 000 us = 4 Hz

    /* CAN Constants */
    const uint32_t VEH_CAN_BAUDRATE = 1000000;
    const uint32_t DV_CAN_BAUDRATE = 500000; // IMD default (configurable 125k...1M)
} // namespace ACUConstants

#endif
