#ifndef ADC_INTERFACE_HPP
#define ADC_INTERFACE_HPP

/* ETL Library Includes */
#include <etl/singleton.h>

/* External Includes */
#include <ADS7953Interface.hpp>

using pin = uint8_t;


namespace vcf_adc_default_parameters
{
    constexpr const unsigned int NUM_CHANNELS = ads7953_defaults_parameters::NUM_CHANNELS;
    constexpr uint8_t TEENSY_ADC_RESOLUTION_BITS = 12; // Teensy analogRead() -> 0..4095
    constexpr const uint8_t ADC_LAST_CHANNEL = ads7953_defaults_parameters::LAST_CHANNEL; // all 16 channels used
} // namespace vcf_adc_default_parameters

/**
 * @brief SPI0 pinout for ADS7953 on CB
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
    // Teensy reads
    uint8_t shdn_E_channel; // 2.6 V
    uint8_t fl_suspot_channel;
    uint8_t fr_suspot_channel;
    uint8_t ebs_pressure_1_channel;
    uint8_t ebs_pressure_2_channel;
    uint8_t fl_brake_pressure_channel;
    uint8_t fr_brake_pressure_channel;
    uint8_t analog_steering_1_channel;
    uint8_t analog_steering_2_channel;
    uint8_t accel_1_channel;
    uint8_t accel_2_channel;
    uint8_t brake_load_cell_channel;
    uint8_t brake_high_channel; // digital input (digitalRead), not analog

    // ADS7953 on CB
    uint8_t shdn_A_channel;
    uint8_t shdn_B_channel;
    uint8_t shdn_D_channel;
    uint8_t shdn_F_channel;
    uint8_t shdn_G_channel;
    uint8_t shdn_H_channel;
    uint8_t strain_gauge_1_channel;
    uint8_t strain_gauge_2_channel;
    uint8_t strain_gauge_3_channel;
    uint8_t strain_gauge_4_channel;
    uint8_t strain_gauge_5_channel;
    uint8_t fl_load_cell_channel;
    uint8_t fr_load_cell_channel;
    uint8_t track_dist_1_channel;
    uint8_t track_dist_2_channel;
    uint8_t track_temp_channel;
};

struct ADCScales_s
{
    // Teensy reads
    float shdn_E_scale;
    float fl_suspot_scale;
    float fr_suspot_scale;
    float ebs_pressure_1_scale;
    float ebs_pressure_2_scale;
    float fl_brake_pressure_scale;
    float fr_brake_pressure_scale;
    float analog_steering_1_scale;
    float analog_steering_2_scale;
    float accel_1_scale;
    float accel_2_scale;
    float brake_load_cell_scale;

    // ADS7953 on CB
    float shdn_A_scale;
    float shdn_B_scale;
    float shdn_D_scale;
    float shdn_F_scale;
    float shdn_G_scale;
    float shdn_H_scale;
    float strain_gauge_1_scale;
    float strain_gauge_2_scale;
    float strain_gauge_3_scale;
    float strain_gauge_4_scale;
    float strain_gauge_5_scale;
    float fl_load_cell_scale;
    float fr_load_cell_scale;
    float track_dist_1_scale;
    float track_dist_2_scale;
    float track_temp_scale;
};

struct ADCOffsets_s
{
    // Teensy reads
    float shdn_E_offset;
    float fl_suspot_offset;
    float fr_suspot_offset;
    float ebs_pressure_1_offset;
    float ebs_pressure_2_offset;
    float fl_brake_pressure_offset;
    float fr_brake_pressure_offset;
    float analog_steering_1_offset;
    float analog_steering_2_offset;
    float accel_1_offset;
    float accel_2_offset;
    float brake_load_cell_offset;

    // // ADS7953 on CB
    float shdn_A_offset;
    float shdn_B_offset;
    float shdn_D_offset;
    float shdn_F_offset;
    float shdn_G_offset;
    float shdn_H_offset;
    float strain_gauge_1_offset;
    float strain_gauge_2_offset;
    float strain_gauge_3_offset;
    float strain_gauge_4_offset;
    float strain_gauge_5_offset;
    float fl_load_cell_offset;
    float fr_load_cell_offset;
    float track_dist_1_offset;
    float track_dist_2_offset;
    float track_temp_offset;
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
    AnalogConversion_s shdn_E;
    AnalogConversion_s fl_suspot;
    AnalogConversion_s fr_suspot;
    AnalogConversion_s ebs_pressure_1;
    AnalogConversion_s ebs_pressure_2;
    AnalogConversion_s fl_brake_pressure;
    AnalogConversion_s fr_brake_pressure;
    AnalogConversion_s analog_steering_1;
    AnalogConversion_s analog_steering_2;
    AnalogConversion_s accel_1;
    AnalogConversion_s accel_2;
    AnalogConversion_s brake_load_cell;
    bool brake_high; // BSPD brake high from VCR, read with digitalRead()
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
              vcf_adc_default_parameters::ADC_LAST_CHANNEL) {};

    /**
     * @brief Sets the Teensy read pins to INPUT and analogRead() to 12 bits, then programs the ADS7953.
     *        Call once after SPI.begin() and before the first tick() / tickTeensy().
     */
    void init();

    /**
     * @brief ADS7953: converts the last finished sweep and starts the next one (non-blocking).
     */
    void tickADC() { _adc.tick(); }

    /**
     * @brief Teensy pins: reads every Teensy-read signal with analogRead() and applies its scale/offset.
     */
    void tickTeensy();

    /**
     * @return Number of ADS7953 sweeps finished since init().
     */
    uint32_t getSweepCount() const { return _adc.getSweepCount(); }

    /* -------------------- Teensy reads -------------------- */
    AnalogConversion_s getShdnE();
    AnalogConversion_s getFLSuspot();
    AnalogConversion_s getFRSuspot();
    AnalogConversion_s getEBSPressure1();
    AnalogConversion_s getEBSPressure2();
    AnalogConversion_s getFLBrakePressure();
    AnalogConversion_s getFRBrakePressure();
    AnalogConversion_s getAnalogSteering1();
    AnalogConversion_s getAnalogSteering2();
    AnalogConversion_s getAccel1();
    AnalogConversion_s getAccel2();
    AnalogConversion_s getBrakeLoadCell();
    bool isBrakeHigh();
    const TeensyReads_s &getTeensyReads() const { return _teensy_reads; }

    /* -------------------- Shutdown senses (ADC) -------------------- */
    AnalogConversion_s getShdnA();
    AnalogConversion_s getShdnB();
    AnalogConversion_s getShdnD();
    AnalogConversion_s getShdnF();
    AnalogConversion_s getShdnG();
    AnalogConversion_s getShdnH();

    /* -------------------- Strain gauges (ADC) -------------------- */
    AnalogConversion_s getStrainGauge1();
    AnalogConversion_s getStrainGauge2();
    AnalogConversion_s getStrainGauge3();
    AnalogConversion_s getStrainGauge4();
    AnalogConversion_s getStrainGauge5();

    /* -------------------- Load cells (ADC) -------------------- */
    AnalogConversion_s getFLLoadCell();
    AnalogConversion_s getFRLoadCell();

    /* -------------------- Track sensors (ADC) -------------------- */
    AnalogConversion_s getTrackDist1();
    AnalogConversion_s getTrackDist2();
    AnalogConversion_s getTrackTemp();

    /**
     * @brief Update the filtered values for the load cells. Uses iir filter.
     */
    void updateFilteredValues(float alpha);

    /**
     * @return Filtered Front Left Load Cell
     */
    float getFilteredFLLoadCell();

    /**
     * @return Filtered Front Right Load Cell
     */
    float getFilteredFRLoadCell();

  private:
    ADCInterfaceParams_s _adc_parameters = {};
    EventResponder _spi_event;

    // ADS7953 on the connector board. Used for SHDN senses, strain gauges, load cells, and track sensors.
    ADS7953 _adc;

    // Latest Teensy reads, updated by tickTeensy().
    TeensyReads_s _teensy_reads = {};

    float _fl_load_cell_filtered = 0.0f;
    float _fr_load_cell_filtered = 0.0f;

    std::array<float, vcf_adc_default_parameters::NUM_CHANNELS> _adcScales();
    std::array<float, vcf_adc_default_parameters::NUM_CHANNELS> _adcOffsets();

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