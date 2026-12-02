#ifndef ADC_INTERFACE_HPP
#define ADC_INTERFACE_HPP

/* ETL Library */
#include "etl/singleton.h"

/* External Includes*/
#include "MAX114XInterface.hpp"
#include "SharedFirmwareTypes.h"

using pin = uint8_t;


namespace adc_default_parameters
{
    constexpr float TEENSY41_MAX_INPUT_VOLTAGE = 3.3F;
    constexpr float TEENSY41_MIN_DIGITAL_READ_VOLTAGE_THRESH = 0.5F;
    constexpr float TEENSY41_MAX_DIGITAL_READ_VOLTAGE_THRESH = 2.8F;
    constexpr float SHUTDOWN_VOLTAGE_DIGITAL_THRESHOLD = 12.0F;

    /**
     * iso175C-32-SS: OKHS enabling time t_start <= 5 s with fast start (default power-on profile), 10 s = 2x margin.
     * IMD_OK is forced true during this window so boot doesn't latch an IMD fault.
     */
    constexpr uint16_t IMD_STARTUP_TIME = 10000;

    constexpr uint8_t MAX114X_VERSION = 8;
    constexpr uint8_t NUM_MAX1148_CHANNELS = 8;
}; // namespace adc_default_parameters

struct ADCPinout_s
{
    pin teensy_mcu_id_sense_pin;
    pin teensy_24V_sense_pin;
    pin teensy_shdn_t_sense_pin;
    pin teensy_shdn_v_sense_pin;
    pin teensy_imd_ok_sense_pin;

    pin teensy_ts_under_90_sense_pin;
    pin teensy_ts_under_95_sense_pin;
    pin teensy_pack_uv_ok_sense_pin;
    pin teensy_hv_volts_ok_sense_pin;

    pin teensy_bspd_current_sense_pin;
    pin teensy_bspd_reference_sense_pin;
    pin teensy_bspd_current_high_sense_pin;
    pin teensy_bspd_signal_missing_sense_pin;

    pin teensy_main_air_plus_sense_pin;
    pin teensy_precharge_sense_pin;
    pin teensy_precharge_hw_sense_pin;
    pin teensy_precharge_delay_out_sense_pin;

    // MAX114X
    pin spiPinCS;
    pin adc_not_shdn_pin;
};

struct ADCChannels_s
{
    int ts_check_out_filtered;      // TS+
    int ts_voltage_sense;
    int pack_voltage_sense;
    int current_shunt_out;
    int shunt_current_p;
    int shunt_current_n;
    int ts_out_filtered_channel;    // TS+
    int pack_out_filtered_channel;  // Pack+
};

struct ADCConfigs_s
{
    uint16_t imd_startup_time;
    float teensy41_max_input_voltage;
    int spiSpeed;
};
struct ADCConversions_s
{
    float shutdown_conv_factor;
    float precharge_conv_factor;
    float pack_and_ts_out_conv_factor;
    float shdn_out_conv_factor;
    float bspd_current_conv_factor;
    float glv_conv_factor;

    float std_5V_to_3V3_conversion_factor;
};

struct ADCThresholds_s
{
    float teensy41_min_digital_read_voltage_thresh;
    float teensy41_max_digital_read_voltage_thresh;
    float shutdown_voltage_digital_threshold;
};

struct ADCScales_s
{
    float ts_check_out_filtered_scale;
    float ts_voltage_sense_scale;
    float pack_voltage_sense_scale;
    float current_shunt_out_scale;
    float shunt_current_p_scale;
    float shunt_current_n_scale;
    float ts_out_filtered_scale;
    float pack_out_filtered_scale;
};

struct ADCOffsets_s
{
    float ts_check_out_filtered_offset;
    float ts_voltage_sense_offset;
    float pack_voltage_sense_offset;
    float current_shunt_out_offset;
    float shunt_current_p_offset;
    float shunt_current_n_offset;
    float ts_out_filtered_offset;
    float pack_out_filtered_offset;
};

struct MAX114XChannels_s
{
    CHANNEL_TYPE_e channelPair0;
    CHANNEL_TYPE_e channelPair1;
    CHANNEL_TYPE_e channelPair2;
    CHANNEL_TYPE_e channelPair3;
};

struct ADCInterfaceParams_s
{
    ADCPinout_s pinout;
    ADCChannels_s channels;
    ADCConfigs_s configs;
    ADCConversions_s conversions;
    ADCThresholds_s thresholds;
    ADCScales_s scales;
    ADCOffsets_s offsets;
    MAX114XChannels_s pairs;
    int spiSpeed;
    float bit_resolution;
};

class ADCInterface
{
  public:
    ADCInterface(
        ADCPinout_s pinout,
        ADCChannels_s channels,
        ADCConversions_s conversions,
        ADCScales_s scales,
        ADCOffsets_s offsets,
        MAX114XChannels_s pairs,
        int spiSpeed,
        float bit_resolution,
        ADCConfigs_s configs =
            {.imd_startup_time = adc_default_parameters::IMD_STARTUP_TIME, .teensy41_max_input_voltage = adc_default_parameters::TEENSY41_MAX_INPUT_VOLTAGE},
        ADCThresholds_s thresholds =
            {.teensy41_min_digital_read_voltage_thresh = adc_default_parameters::TEENSY41_MIN_DIGITAL_READ_VOLTAGE_THRESH,
             .teensy41_max_digital_read_voltage_thresh = adc_default_parameters::TEENSY41_MAX_DIGITAL_READ_VOLTAGE_THRESH,
             .shutdown_voltage_digital_threshold = adc_default_parameters::SHUTDOWN_VOLTAGE_DIGITAL_THRESHOLD})
        : _adc_parameters{
              pinout,
              channels,
              configs,
              [=]() mutable
              {
                  conversions.shutdown_conv_factor = (configs.teensy41_max_input_voltage / bit_resolution) / conversions.shutdown_conv_factor;
                  conversions.precharge_conv_factor = (configs.teensy41_max_input_voltage / bit_resolution) / conversions.precharge_conv_factor;
                  conversions.pack_and_ts_out_conv_factor = (configs.teensy41_max_input_voltage / bit_resolution) / conversions.pack_and_ts_out_conv_factor;
                  conversions.shdn_out_conv_factor = (configs.teensy41_max_input_voltage / bit_resolution) / conversions.shdn_out_conv_factor;
                  conversions.bspd_current_conv_factor = (configs.teensy41_max_input_voltage / bit_resolution) / conversions.bspd_current_conv_factor;
                  conversions.glv_conv_factor = (configs.teensy41_max_input_voltage / bit_resolution) / conversions.glv_conv_factor;
                  conversions.std_5V_to_3V3_conversion_factor =
                      (configs.teensy41_max_input_voltage / bit_resolution) / conversions.std_5V_to_3V3_conversion_factor;
                  return conversions;
              }(),
              thresholds,
              scales,
              offsets,
              pairs,
              spiSpeed,
              bit_resolution},
          _max114x_instance(
              SPIParams_s{.spiPinCS = _adc_parameters.pinout.spiPinCS, .spiSpeed = _adc_parameters.spiSpeed, .spiBus = SPI},
              _max114x_spi_event,
              _adc_parameters.pinout.adc_not_shdn_pin,
              std::array<float, adc_default_parameters::NUM_MAX1148_CHANNELS>{
                  _adc_parameters.scales.ts_check_out_filtered_scale,
                  _adc_parameters.scales.ts_voltage_sense_scale,
                  _adc_parameters.scales.pack_voltage_sense_scale,
                  _adc_parameters.scales.current_shunt_out_scale,
                  _adc_parameters.scales.shunt_current_p_scale,
                  _adc_parameters.scales.shunt_current_n_scale,
                  _adc_parameters.scales.ts_out_filtered_scale,
                  _adc_parameters.scales.pack_out_filtered_scale,
              }
                  .data(),
              std::array<float, adc_default_parameters::NUM_MAX1148_CHANNELS>{
                  _adc_parameters.offsets.ts_check_out_filtered_offset,
                  _adc_parameters.offsets.ts_voltage_sense_offset,
                  _adc_parameters.offsets.pack_voltage_sense_offset,
                  _adc_parameters.offsets.current_shunt_out_offset,
                  _adc_parameters.offsets.shunt_current_p_offset,
                  _adc_parameters.offsets.shunt_current_n_offset,
                  _adc_parameters.offsets.ts_out_filtered_offset,
                  _adc_parameters.offsets.pack_out_filtered_offset,
              }
                  .data(),
              std::array<CHANNEL_TYPE_e, adc_default_parameters::NUM_MAX1148_CHANNELS / 2>{
                  _adc_parameters.pairs.channelPair0,
                  _adc_parameters.pairs.channelPair1,
                  _adc_parameters.pairs.channelPair2,
                  _adc_parameters.pairs.channelPair3}) {};

    /**
     * @pre constructor called and instance created
     * @post Pins on Teensy configured and written as IN/OUT
     */
    void init(uint32_t init_millis);

    /**
     * Samples from MAX114X adc
     */
    void tick();

    /**
     * @return the voltage of the MCU ID pin.
     */
    volt readMCUID();

    /**
     * @return the voltage of GLV, nominal 24V
     */
    volt readGLV();

    /**
     * @return the voltage of SHDN T.
     */
    volt readShdnT();

    /**
     * @return the voltage of SHDN V.
     */
    volt readShdnV();

    /// TODO: Add a isShdnT and isShdnV high method, check against some threshold probably. 23V?

    /**
     * @return the state of the IMD, HIGH = NO FAULT
     */
    bool isIMDOk(uint32_t curr_millis);

    /**
     * @return the output of the TS+_OUT and 90% of PACK+_OUT comparator.
     */
    bool isTSUnder90PercentPack();

    /**
     * @return the output of the TS+_OUT and 95% of PACK+_OUT comparator.
     */
    bool isTSUnder95PercentPack();

    /**
     * @return the output of the PACK+_OUT comparator and 3.473V comparator. HIGH = No undervoltage.
     * @note UV trips at 3.473 volts -> ~70% of nominal pack voltage.
     */
    bool isPackUVOk();

    /**
     * @return the output of the PACK_UV and PACK_OV logic AND gate. HIGH = No undervoltage or overvoltage.
     * @note OV trips at 4.9757 volts -> ~79% of nominal pack voltage.
     */
    bool isPackVoltageOk();

    /**
     * @return the voltage of BSPD_CURR_P from TSB.
     */
    volt readBspdCurrentSense();

    /**
     * @return the voltage of BSPD_CURR_N from TSB.
     */
    volt readBspdReferenceSense();

    /**
     * @return the voltage/output of the comparator between 1.65V and output of diff amp between BSPD_CURR +/-.
     */
    volt readBspdCurrentHighSense();

    /**
     * @return the output of a logic OR gate. HIGH = OOR fault/signal is missing.
     * @note Input to the logic gate checks OOR for both current and reference.
     */
    bool isBspdSignalMissing();

    /**
     * uh this might be named wrong
     */
    bool isMainAIRClosed();

     /**
     * @return the state of PRECHARGE, HIGH = precharge relay is closed
     * @note Output of the last precharge logic gate.
     */
    bool isPrechargeRelayClosed();

    /**
     * @return the state of
     * @note Output of the
     */
    bool readPrechargeHW();

    /**
     *
     */
    volt readPrechargeDelayOutSense();

    /**
     * @return ADC parameters
     */
    const ADCInterfaceParams_s& get_adc_params() const;

    /**
     * @return true if still within IMD startup period
     */
    bool is_in_imd_startup_period() const;

  private:
    const ADCInterfaceParams_s _adc_parameters = {};

    /**
     * @brief DMA completion event for the MAX114X. Declared before _max114x_instance so it is
     *        constructed first, since the MAX114X holds a reference to it.
     */
    EventResponder _max114x_spi_event;

    MAX114XInterface<adc_default_parameters::NUM_MAX1148_CHANNELS, adc_default_parameters::MAX114X_VERSION> _max114x_instance;

    /**
     * @brief true while within the IMD startup window (set in init())
     */
    bool _in_imd_startup_period;

    /**
     * @brief timestamp captured in init()
     */
    uint32_t _init_millis = 0;
};

using ADCInterfaceInstance = etl::singleton<ADCInterface>;

#endif
