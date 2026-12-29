#ifndef VCF_CONSTANTS
#define VCF_CONSTANTS

/* External Includes */
#include <cstddef>
#include <cstdint>

using pin = uint8_t;
using degree = float;
using time_us = uint32_t;


namespace VCFInterfaces
{
    /* Serial */
    constexpr size_t SERIAL_BAUDRATE = 115200;

    /* IIR Filter Alphas */
    constexpr float LOADCELL_IIR_FILTER_ALPHA = 0.01f;

    /* ADC - external on Connector Board */
    constexpr pin ADC_CS = 10;
    constexpr pin ADC_MOSI = 11;
    constexpr pin ADC_MISO = 12;
    constexpr pin ADC_SCK = 13;
    constexpr int ADC_SPI_SPEED = 4'000'000; // ADS7953 max is 20 MHz

    // ADC channels (0 - 15)
    constexpr uint8_t ADC_CHANNEL_SHDN_F = 0;
    constexpr uint8_t ADC_CHANNEL_STRAIN_GAUGE_1 = 1;
    constexpr uint8_t ADC_CHANNEL_STRAIN_GAUGE_2 = 2;
    constexpr uint8_t ADC_CHANNEL_STRAIN_GAUGE_3 = 3;
    constexpr uint8_t ADC_CHANNEL_STRAIN_GAUGE_4 = 4;
    constexpr uint8_t ADC_CHANNEL_STRAIN_GAUGE_5 = 5;
    constexpr uint8_t ADC_CHANNEL_FL_LOAD_CELL = 6;
    constexpr uint8_t ADC_CHANNEL_TRACK_DIST_1 = 7;
    constexpr uint8_t ADC_CHANNEL_TRACK_DIST_2 = 8;
    constexpr uint8_t ADC_CHANNEL_FR_LOAD_CELL = 9;
    constexpr uint8_t ADC_CHANNEL_TRACK_TEMP = 10;
    constexpr uint8_t ADC_CHANNEL_SHDN_D = 11;
    constexpr uint8_t ADC_CHANNEL_SHDN_B = 12;
    constexpr uint8_t ADC_CHANNEL_SHDN_A = 13;
    constexpr uint8_t ADC_CHANNEL_SHDN_G = 14;
    constexpr uint8_t ADC_CHANNEL_SHDN_H = 15;

    // Teensy read pins
    constexpr pin TEENSY_EBS_PRESSURE_1_PIN = 14;
    constexpr pin TEENSY_EBS_PRESSURE_2_PIN = 15;
    constexpr pin TEENSY_ANALOG_STEERING_1_PIN = 20;
    constexpr pin TEENSY_ANALOG_STEERING_2_PIN = 21;
    constexpr pin TEENSY_ACCEL_1_PIN = 22;
    constexpr pin TEENSY_ACCEL_2_PIN = 23;
    constexpr pin TEENSY_SHDN_E_PIN = 25; // 2.6 V
    constexpr pin TEENSY_BRAKE_LOAD_CELL_PIN = 27;
    constexpr pin TEENSY_BRAKE_HIGH_PIN = 32;
    constexpr pin TEENSY_FL_SUSPOT_PIN = 38;
    constexpr pin TEENSY_FR_SUSPOT_PIN = 39;
    constexpr pin TEENSY_FL_BRAKE_PRESSURE_PIN = 40;
    constexpr pin TEENSY_FR_BRAKE_PRESSURE_PIN = 41;

    /* Teensy read scaling and offsets */
    /// TODO: calibrate
    constexpr float TEENSY_BRAKE_LOAD_CELL_SCALE = 1.0f;
    constexpr float TEENSY_BRAKE_LOAD_CELL_OFFSET = 0.0f;
    constexpr float TEENSY_SHDN_E_SCALE = 1.0f;
    constexpr float TEENSY_SHDN_E_OFFSET = 0.0f;
    constexpr float TEENSY_FL_SUSPOT_SCALE = 1.0f;
    constexpr float TEENSY_FL_SUSPOT_OFFSET = 0.0f;
    constexpr float TEENSY_FR_SUSPOT_SCALE = 1.0f;
    constexpr float TEENSY_FR_SUSPOT_OFFSET = 0.0f;
    // EBS pressure (from FDC): (3.3 V / 4095 counts) * 125 psi/V - 37.5 psi
    constexpr float TEENSY_EBS_PRESSURE_1_SCALE = (3.3f / 4095.0f) * 125.0f;
    constexpr float TEENSY_EBS_PRESSURE_1_OFFSET = -37.5f;
    constexpr float TEENSY_EBS_PRESSURE_2_SCALE = (3.3f / 4095.0f) * 125.0f;
    constexpr float TEENSY_EBS_PRESSURE_2_OFFSET = -37.5f;
    // Brake pressure is sent as raw counts in BRAKE_PRESSURE (RDC converts: psi = (raw - 372) / 4096 * 2500)
    constexpr float TEENSY_FL_BRAKE_PRESSURE_SCALE = 1.0f;
    constexpr float TEENSY_FL_BRAKE_PRESSURE_OFFSET = 0.0f;
    constexpr float TEENSY_FR_BRAKE_PRESSURE_SCALE = 1.0f;
    constexpr float TEENSY_FR_BRAKE_PRESSURE_OFFSET = 0.0f;
    constexpr float EBS_PRESSURE_MIN_PSI = 0.0f;   // EBS_DATA ebs_air_pressure_* is 8-bit psi, so clamp to 0-255
    constexpr float EBS_PRESSURE_MAX_PSI = 255.0f;
    constexpr float TEENSY_ANALOG_STEERING_1_SCALE = 1.0f;
    constexpr float TEENSY_ANALOG_STEERING_1_OFFSET = 0.0f;
    constexpr float TEENSY_ANALOG_STEERING_2_SCALE = 1.0f;
    constexpr float TEENSY_ANALOG_STEERING_2_OFFSET = 0.0f;
    constexpr float TEENSY_ACCEL_1_SCALE = 1.0f;
    constexpr float TEENSY_ACCEL_1_OFFSET = 0.0f;
    constexpr float TEENSY_ACCEL_2_SCALE = 1.0f;
    constexpr float TEENSY_ACCEL_2_OFFSET = 0.0f;

    /* ADC scaling and offsets */
    // TODO: SHDN scale was calibrated on the MCP3208; re-check against the ADS7953 (2.5 V VREF) divider.
    constexpr float SHDN_SCALE = 0.00697841165926f; // ADC read -> shutdown voltage
    constexpr float SHDN_OFFSET = 0.0f;

    constexpr float STRAIN_GAUGE_SCALE = 1.0f; // TODO: calibrate
    constexpr float STRAIN_GAUGE_OFFSET = 0.0f;

    constexpr float FL_LOADCELL_SCALE = 1.0f; // TODO: calibrate
    constexpr float FL_LOADCELL_OFFSET = 0.0f;
    constexpr float FR_LOADCELL_SCALE = 1.0f; // TODO: calibrate
    constexpr float FR_LOADCELL_OFFSET = 0.0f;

    constexpr float TRACK_DIST_SCALE = 1.0f; // TODO: calibrate
    constexpr float TRACK_DIST_OFFSET = 0.0f;
    constexpr float TRACK_TEMP_SCALE = 1.0f; // TODO: calibrate
    constexpr float TRACK_TEMP_OFFSET = 0.0f;

    /* Dashboard GPIO */
    constexpr int BRIGHTNESS_CONTROL_PIN = 26; // BUTTON_1 on schematic
    constexpr int BUTTON_2 = 27;               // BUTTON_2 on schematic
    constexpr int BTN_PRESET_READ = 28;        // Pedals recal button
    constexpr int BTN_START_READ = 29;         // RTD on schematic
    constexpr int BTN_DATA_READ = 30;          // DATA_MARK on schematic
    constexpr int BTN_MC_CYCLE_READ = 31;      // DB/MC_RESET on schematic
    constexpr int BUZZER_CONTROL_PIN = 32;

    /* Watchdog Interface */
    constexpr pin WATCHDOG_KICK_PIN = 36;
    constexpr pin SOFTWARE_OK_PIN = 37; // Watchdog's !MR pin

    /* Neopixel Interface */
    constexpr int NEOPIXEL_CONTROL_PIN = 33;
} // namespace VCFInterfaces
namespace VCFSystems
{
    /* IO Expander */
    constexpr uint8_t IO_EXPANDER_ADDR = 0x20;

    /* Neopixel Controller */
    constexpr int NEOPIXEL_COUNT = 16;

    /**
     * EEPROM layout. Each calibration is one struct stored with a magic number (see TeensyEEPROMInterface).
     * Change a struct's magic whenever its layout changes, so old bytes are not read as the new layout.
     *
     *     PEDALS_CALIBRATION_ADDR    [0,  16)  magic + PedalsCalibrationEEPROM_s (12 B)
     *     STEERING_CALIBRATION_ADDR  [32, 68)  magic + SteeringCalibrationEEPROM_s (32 B)
     */
    struct PedalsCalibrationEEPROM_s
    {
        uint16_t apps_1_min_pedal_travel_counts;
        uint16_t apps_1_max_pedal_travel_counts;
        uint16_t apps_2_min_pedal_travel_counts;
        uint16_t apps_2_max_pedal_travel_counts;
        uint16_t min_brake;
        uint16_t max_brake;
    };

    struct SteeringCalibrationEEPROM_s
    {
        uint32_t analog_min_raw;
        uint32_t analog_max_raw;
        uint32_t digital_min_raw;
        uint32_t digital_max_raw;
        int32_t analog_min_valid_raw;
        int32_t analog_max_valid_raw;
        int32_t digital_min_valid_raw;
        int32_t digital_max_valid_raw;
    };

    constexpr uint32_t PEDALS_CALIBRATION_ADDR = 0;
    constexpr uint32_t PEDALS_CALIBRATION_MAGIC = 0x50454431; // "PED1"

    constexpr uint32_t STEERING_CALIBRATION_ADDR = 32;
    constexpr uint32_t STEERING_CALIBRATION_MAGIC = 0x53544531; // "STE1"

    // All zeros = uncalibrated. Pedals read 0% (min == max) and steering is out of range until a calibration is saved.
    constexpr PedalsCalibrationEEPROM_s DEFAULT_PEDALS_CALIBRATION = {};
    constexpr SteeringCalibrationEEPROM_s DEFAULT_STEERING_CALIBRATION = {};

    /* Steering System */
    constexpr float ANALOG_TOLERANCE = 0.05f;                // +/- 5% sensor tolerance
    constexpr float DIGITAL_TOLERANCE = 0.05f;               // +/- 0.2 degree error
    constexpr degree ERROR_BETWEEN_SENSORS_TOLERANCE = 5.0f; // degrees
    constexpr degree MAX_DTHETA_THRESHOLD = 50.0f;           // max angle change per sample (degrees)
    constexpr degree DEG_PER_COUNT_DIGITAL = 360.0f / 16384.0f;
    constexpr degree DEG_PER_COUNT_ANALOG = 360.0f / 3686.4f;

    /* Pedals System */
    constexpr float ACCEL_ACTIVATION_PERCENTAGE = 0.10f;
    constexpr float BRAKE_ACTIVATION_PERCENTAGE = 0.50f;
    constexpr float BRAKE_MECHANICAL_ACTIVATION_PERCENTAGE = 0.5f;
    constexpr float BRAKE_HIGH_PLAUSIBILITY_PERCENTAGE = 0.05f; // TODO: tune against the BSPD brake high threshold

    /* Load cells */
    constexpr float LBS_TO_NEWTONS = 4.4482216153f;

} // namespace VCFSystems

namespace VCFConstants
{
    /* Task Times */
    constexpr uint8_t WATCHDOG_PRIORITY = 1;
    constexpr time_us WATCHDOG_KICK_PERIOD_US = 10000; // 10 000 us = 100 Hz

    constexpr uint8_t SAMPLE_CAN_DATA_PRIORITY = 2;
    constexpr time_us SAMPLE_CAN_DATA_PERIOD_US = 100; // 100 us = 10 kHz

    constexpr uint8_t PEDALS_SAMPLE_PRIORITY = 3;
    constexpr time_us PEDALS_SAMPLE_PERIOD_US = 500; // 500 us = 2 kHz

    constexpr uint8_t STEERING_SAMPLE_PRIORITY = 4;
    constexpr time_us STEERING_SAMPLE_PERIOD_US = 1000; // 1 000 us = 1 kHz

    constexpr uint8_t LOADCELL_SAMPLE_PRIORITY = 5;
    constexpr time_us LOADCELL_SAMPLE_PERIOD_US = 250; // 250 us = 4 kHz

    constexpr uint8_t VCF_DATA_SEND_PRIORITY = 6;
    constexpr time_us VCF_DATA_SEND_PERIOD_US = 4000; // 4 000 us = 250 Hz

    constexpr uint8_t CAN_SEND_PRIORITY = 9;
    constexpr time_us CAN_SEND_PERIOD_US = 2000; // 2 000 us = 500 Hz

    constexpr uint8_t DASH_SAMPLE_PRIORITY = 11;
    constexpr time_us DASH_SAMPLE_PERIOD_US = 100000; // 100 000 us = 10 Hz

    constexpr uint8_t ETHERNET_SEND_PRIORITY = 12;
    constexpr time_us ETHERNET_SEND_PERIOD_US = 100000; // 100 000 us = 10Hz

    constexpr uint8_t BUZZER_PRIORITY = 13;
    constexpr time_us BUZZER_WRITE_PERIOD_US = 100000; // 100 000 us = 10 Hz

    constexpr uint8_t NEOPIXEL_UPDATE_PRIORITY = 14;
    constexpr time_us NEOPIXEL_UPDATE_PERIOD_US = 100000; // 100 000 us = 10 Hz

    constexpr uint8_t PEDALS_RECALIBRATION_PRIORITY = 20;
    constexpr time_us PEDALS_RECALIBRATION_PERIOD_US = 100000; // 100 000 us = 10 Hz

    constexpr uint8_t STEERING_RECALIBRATION_PRIORITY = 21;
    constexpr time_us STEERING_RECALIBRATION_PERIOD_US = 100000; // 100 000 us = 10 Hz

    constexpr uint8_t DEBUG_PRIORITY = 50;
    constexpr time_us DEBUG_PERIOD_US = 10000; // 10 000 us = 2 Hz

    /* CAN Constants */
    constexpr uint32_t FAUX_CAN_BAUDRATE = 1'000'000;           // 1 000 000 = 1 Mbit/s
    // TELEM is CAN FD (Teensy CAN3). Every node on TELEM must use the same nominal + data bitrates.
    constexpr uint32_t TELEM_CAN_BAUDRATE = 1'000'000;          // 1 000 000 = 1 Mbit/s nominal (arbitration) bitrate
    constexpr uint32_t TELEM_CAN_FD_DATA_BAUDRATE = 5'000'000;  // 5 000 000 = 5 Mbit/s data-phase bitrate
    constexpr uint32_t TELEM_CAN_FD_PROPDELAY_NS = 190;         // hmm maybe remove: transceiver + bus propagation delay
    constexpr uint32_t TELEM_CAN_FD_BUS_LENGTH_M = 1;           // hmm maybe remove: TODO: set to the real TELEM bus length
    constexpr uint32_t TELEM_CAN_FD_SAMPLE_POINT_PERCENT = 75;
} // namespace VCFConstants

#endif /* VCF_CONSTANTS */
