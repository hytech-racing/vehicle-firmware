#ifndef ADC_INTERFACE_HPP
#define ADC_INTERFACE_HPP

/* ETL Library Includes */
#include <etl/singleton.h>

/* External Includes */
#include <ADS7953Interface.hpp>

#include <array>

namespace vcr_adc_default_parameters
{
    constexpr const unsigned int NUM_CHANNELS = ads7953_defaults_parameters::NUM_CHANNELS;
    constexpr uint8_t TEENSY_ADC_RESOLUTION_BITS = 12;                                     // Teensy analogRead() -> 0..4095
    constexpr const uint8_t ADC_LAST_CHANNEL = ads7953_defaults_parameters::LAST_CHANNEL; // all 16 channels used
} // namespace vcr_adc_default_parameters

/**
 * @brief SPI pinout for the ADS7953 on VCR
 */
struct ADCPinout_s
{
    uint8_t spi_cs_pin;
    uint8_t spi_miso_pin;
    uint8_t spi_mosi_pin;
    uint8_t spi_sck_pin;
    int spi_speed;
};

struct ADCChannels_s
{
    // Teensy reads (these hold Teensy pin numbers, not ADS7953 channels)
    uint8_t shdn_vcr_ok_channel;
    uint8_t bms_ok_channel;
    uint8_t imd_ok_channel;
    uint8_t bspd_ok_channel;
    uint8_t coolant_mass_flowrate_channel;
    uint8_t thermistor_3_channel;

    // ADS7953
    uint8_t inv_coolant_1_channel;
    uint8_t inv_coolant_2_channel;
    uint8_t motor_coolant_1_channel;
    uint8_t motor_coolant_2_channel;
    uint8_t rl_load_cell_channel;
    uint8_t rl_sus_pot_channel;
    uint8_t rr_sus_pot_channel;
    uint8_t rr_load_cell_channel;
    uint8_t shdn_L_channel;
    uint8_t shdn_K_channel;
    uint8_t shdn_J_channel;
    uint8_t shdn_I_channel;
    uint8_t shdn_H_channel;
    uint8_t thermistor_0_channel;
    uint8_t thermistor_1_channel;
    uint8_t thermistor_2_channel;
};

struct ADCScales_s
{
    // Teensy reads
    float shdn_vcr_ok_scale;
    float bms_ok_scale;
    float imd_ok_scale;
    float bspd_ok_scale;
    float thermistor_3_scale;

    // ADS7953
    float inv_coolant_1_scale;
    float inv_coolant_2_scale;
    float motor_coolant_1_scale;
    float motor_coolant_2_scale;
    float rl_load_cell_scale;
    float rl_sus_pot_scale;
    float rr_sus_pot_scale;
    float rr_load_cell_scale;
    float shdn_L_scale;
    float shdn_K_scale;
    float shdn_J_scale;
    float shdn_I_scale;
    float shdn_H_scale;
    float thermistor_0_scale;
    float thermistor_1_scale;
    float thermistor_2_scale;

    // Thermistor raw -> deg C: offset + scale * ln(raw)
    float thermistor_temp_scale;
};

struct ADCOffsets_s
{
    // Teensy reads
    float shdn_vcr_ok_offset;
    float bms_ok_offset;
    float imd_ok_offset;
    float bspd_ok_offset;
    float thermistor_3_offset;

    // ADS7953
    float inv_coolant_1_offset;
    float inv_coolant_2_offset;
    float motor_coolant_1_offset;
    float motor_coolant_2_offset;
    float rl_load_cell_offset;
    float rl_sus_pot_offset;
    float rr_sus_pot_offset;
    float rr_load_cell_offset;
    float shdn_L_offset;
    float shdn_K_offset;
    float shdn_J_offset;
    float shdn_I_offset;
    float shdn_H_offset;
    float thermistor_0_offset;
    float thermistor_1_offset;
    float thermistor_2_offset;

    // Thermistor raw -> deg C: offset + scale * ln(raw)
    float thermistor_temp_offset;
};

struct ADCInterfaceParams_s
{
    ADCPinout_s pinout;
    ADCChannels_s channels;
    ADCScales_s scales;
    ADCOffsets_s offsets;
};

// Latest conversions of the signals read directly on Teensy pins (updated by ADCInterface::tickTeensy()).
struct TeensyReads_s
{
    AnalogConversion_s shdn_vcr_ok;
    AnalogConversion_s bms_ok;
    AnalogConversion_s imd_ok;
    AnalogConversion_s bspd_ok;
    AnalogConversion_s thermistor_3;
};

class ADCInterface
{
  public:
    ADCInterface(ADCPinout_s pinout, ADCChannels_s channels, ADCScales_s scales, ADCOffsets_s offsets)
        : _adc_parameters{.pinout = pinout, .channels = channels, .scales = scales, .offsets = offsets},
          _adc(
              SPIParams_s{
                  .spiPinCS = pinout.spi_cs_pin,
                  .spiPinSDI = pinout.spi_miso_pin,
                  .spiPinSDO = pinout.spi_mosi_pin,
                  .spiPinCLK = pinout.spi_sck_pin,
                  .spiSpeed = pinout.spi_speed},
              _spi_event,
              _adcScales().data(),
              _adcOffsets().data(),
              vcr_adc_default_parameters::ADC_LAST_CHANNEL) {};

    /**
     * @brief Sets the Teensy read pins to INPUT and analogRead() to 12 bits, then programs the ADS7953.
     *        Call once after SPI.begin() and before the first tickADC() / tickTeensy().
     */
    void init();

    /**
     * @brief ADS7953: converts the last finished sweep and starts the next one (non-blocking).
     */
    void tickADC() { _adc.tick(); }

    /**
     * @brief Teensy pins: reads every Teensy-read signal with analogRead() and applies its scale/offset (blocking).
     */
    void tickTeensy();

    /**
     * @return Number of ADS7953 sweeps finished since init().
     */
    uint32_t getSweepCount() const { return _adc.getSweepCount(); }

    const ADCInterfaceParams_s &getADCParams() const { return _adc_parameters; }

    /* -------------------- Teensy reads -------------------- */
    AnalogConversion_s getShdnVCROk() const;
    AnalogConversion_s getBMSOk() const;
    AnalogConversion_s getIMDOk() const;
    AnalogConversion_s getBSPDOk() const;
    AnalogConversion_s getThermistor3() const;
    const TeensyReads_s &getTeensyReads() const { return _teensy_reads; }

    /* -------------------- Coolant temps (ADC) -------------------- */
    AnalogConversion_s getInvCoolant1() const;
    AnalogConversion_s getInvCoolant2() const;
    AnalogConversion_s getMotorCoolant1() const;
    AnalogConversion_s getMotorCoolant2() const;

    /* -------------------- Load cells / sus pots (ADC) -------------------- */
    AnalogConversion_s getRLLoadCell() const;
    AnalogConversion_s getRRLoadCell() const;
    AnalogConversion_s getRLSusPot() const;
    AnalogConversion_s getRRSusPot() const;

    /* -------------------- Shutdown senses (ADC) -------------------- */
    AnalogConversion_s getShdnH() const;
    AnalogConversion_s getShdnI() const;
    AnalogConversion_s getShdnJ() const;
    AnalogConversion_s getShdnK() const;
    AnalogConversion_s getShdnL() const;

    /* -------------------- Thermistors (THERMISTOR_0-2 on ADC, THERMISTOR_3 on Teensy) -------------------- */
    AnalogConversion_s getThermistor0() const;
    AnalogConversion_s getThermistor1() const;
    AnalogConversion_s getThermistor2() const;

    /**
     * Converts a thermistor reading to degrees C: deg C = offset + (scale * ln(raw)).
     * @param n which thermistor (0-3) to convert
     * @return -1 if an invalid thermistor number is given
     */
    float getThermistorDegreesC(int n) const;

    /**
     * @brief Update the filtered values for the load cells and sus pots. Uses IIR filter.
     */
    void updateFilteredValues(float alpha);

    float getFilteredRLLoadCell() const;
    float getFilteredRRLoadCell() const;
    float getFilteredRLSusPot() const;
    float getFilteredRRSusPot() const;

  private:
    ADCInterfaceParams_s _adc_parameters = {};
    EventResponder _spi_event;

    // ADS7953 on VCR. Used for coolant temps, load cells, sus pots, SHDN senses, and thermistors 0-2.
    ADS7953 _adc;

    // Latest Teensy reads, updated by tickTeensy().
    TeensyReads_s _teensy_reads = {};

    float _rl_load_cell_filtered = 0.0f;
    float _rr_load_cell_filtered = 0.0f;
    float _rl_sus_pot_filtered = 0.0f;
    float _rr_sus_pot_filtered = 0.0f;

    std::array<float, vcr_adc_default_parameters::NUM_CHANNELS> _adcScales();
    std::array<float, vcr_adc_default_parameters::NUM_CHANNELS> _adcOffsets();

    AnalogConversion_s _getChannel(uint8_t channel) const;

    /**
     * @return Helper method that calls analogRead() on the given Teensy pin; converts as well, raw * scale + offset.
     */
    static AnalogConversion_s _readTeensyPin(uint8_t pin, float scale, float offset);

    /**
     * @return updated filtered value based on given alpha, previous filtered value, and new measured value
     */
    static float _applyIIRFilter(float alpha, float prev_value, float new_value);
};

using ADCInterfaceInstance = etl::singleton<ADCInterface>;

#endif // ADC_INTERFACE_HPP
