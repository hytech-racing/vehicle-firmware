#include "ADCInterface.hpp"


void ADCInterface::init(uint32_t init_millis)
{
    // Pin Configuration
    pinMode(_adc_parameters.pinout.teensy_mcu_id_sense_pin, INPUT);
    pinMode(_adc_parameters.pinout.teensy_24V_sense_pin, INPUT);
    pinMode(_adc_parameters.pinout.teensy_shdn_t_sense_pin, INPUT);
    pinMode(_adc_parameters.pinout.teensy_shdn_v_sense_pin, INPUT);
    pinMode(_adc_parameters.pinout.teensy_imd_ok_sense_pin, INPUT);

    pinMode(_adc_parameters.pinout.teensy_ts_under_90_sense_pin, INPUT);
    pinMode(_adc_parameters.pinout.teensy_ts_under_95_sense_pin, INPUT);
    pinMode(_adc_parameters.pinout.teensy_pack_uv_ok_sense_pin, INPUT);
    pinMode(_adc_parameters.pinout.teensy_hv_volts_ok_sense_pin, INPUT);

    pinMode(_adc_parameters.pinout.teensy_bspd_current_sense_pin, INPUT);
    pinMode(_adc_parameters.pinout.teensy_bspd_reference_sense_pin, INPUT);
    pinMode(_adc_parameters.pinout.teensy_bspd_current_high_sense_pin, INPUT);
    pinMode(_adc_parameters.pinout.teensy_bspd_signal_missing_sense_pin, INPUT);

    pinMode(_adc_parameters.pinout.teensy_main_air_plus_sense_pin, INPUT);
    pinMode(_adc_parameters.pinout.teensy_precharge_sense_pin, INPUT);
    pinMode(_adc_parameters.pinout.teensy_precharge_hw_sense_pin, INPUT);
    pinMode(_adc_parameters.pinout.teensy_precharge_delay_out_sense_pin, INPUT);

    _max114x_instance.init();

    _init_millis = init_millis;
    _in_imd_startup_period = true;
}

void ADCInterface::tick()
{
    _max114x_instance.tick();
    // for now, the rest of the teensy reads will not use DMA or interrupts. Just analogRead().
}

volt ADCInterface::readMCUID()
{
    return analogRead(_adc_parameters.pinout.teensy_mcu_id_sense_pin);
}

volt ADCInterface::readGLV()
{
    volt data = static_cast<float>(analogRead(_adc_parameters.pinout.teensy_24V_sense_pin))
                * _adc_parameters.conversions.glv_conv_factor;
    return data;
}

volt ADCInterface::readShdnT()
{
    volt data = static_cast<float>(analogRead(_adc_parameters.pinout.teensy_shdn_t_sense_pin))
                * _adc_parameters.conversions.shutdown_conv_factor;
    return data;
}

volt ADCInterface::readShdnV()
{
    volt data = static_cast<float>(analogRead(_adc_parameters.pinout.teensy_shdn_v_sense_pin))
                * _adc_parameters.conversions.shutdown_conv_factor;
    return data;
}

bool ADCInterface::isIMDOk(uint32_t curr_millis)
{
    if (_in_imd_startup_period)
    {
        if ((curr_millis - _init_millis) >= _adc_parameters.configs.imd_startup_time)
        {
            // give time for IMD to startup
            _in_imd_startup_period = false;
        }
        return true;
    }
    return digitalRead(_adc_parameters.pinout.teensy_imd_ok_sense_pin);
}

bool ADCInterface::isTSUnder90PercentPack()
{
    return digitalRead(_adc_parameters.pinout.teensy_ts_under_90_sense_pin);
}

bool ADCInterface::isTSUnder95PercentPack()
{
    return digitalRead(_adc_parameters.pinout.teensy_ts_under_95_sense_pin);
}

bool ADCInterface::isPackUVOk()
{
    return digitalRead(_adc_parameters.pinout.teensy_pack_uv_ok_sense_pin);
}

bool ADCInterface::isPackVoltageOk()
{
    return digitalRead(_adc_parameters.pinout.teensy_hv_volts_ok_sense_pin);
}

volt ADCInterface::readBspdCurrentSense()
{
    volt data = static_cast<float>(analogRead(_adc_parameters.pinout.teensy_bspd_current_sense_pin))
                * _adc_parameters.conversions.bspd_current_conv_factor;
    return data;
}

volt ADCInterface::readBspdReferenceSense()
{
    volt data = static_cast<float>(analogRead(_adc_parameters.pinout.teensy_bspd_reference_sense_pin))
                * _adc_parameters.conversions.bspd_current_conv_factor;
    return data;
}

volt ADCInterface::readBspdCurrentHighSense()
{
    volt data = static_cast<float>(analogRead(_adc_parameters.pinout.teensy_bspd_current_high_sense_pin))
                * _adc_parameters.conversions.bspd_current_conv_factor;
    return data;
}

bool ADCInterface::isBspdSignalMissing()
{
    return digitalRead(_adc_parameters.pinout.teensy_bspd_signal_missing_sense_pin);
}














volt ADCInterface::read_shdn_voltage()
{
    // 3.3 V for pin voltage cap. and 4095 for bit resolution
    volt data = static_cast<float>(analogRead(_adc_parameters.pinout.teensy_shdn_out_pin)) * _adc_parameters.conversions.shutdown_conv_factor;
    return data;
}

bool ADCInterface::read_shdn_out()
{
    bool data =
        read_shdn_voltage() > _adc_parameters.thresholds.shutdown_voltage_digital_threshold; // read shdn out goes high if shutdown voltage is > 12 volts
    return data;
}

volt ADCInterface::read_shdn_out_voltage()
{
    volt data = static_cast<float>(analogRead(_adc_parameters.pinout.teensy_shdn_out_pin)) * _adc_parameters.conversions.shdn_out_conv_factor;
    return data;
}

volt ADCInterface::read_precharge_voltage()
{
    // 3.3 V for pin voltage cap
    volt data = static_cast<float>(analogRead(_adc_parameters.pinout.teensy_precharge_pin)) * _adc_parameters.conversions.precharge_conv_factor;
    return data;
}

bool ADCInterface::readOverallPrechargeState()
{
    return digitalRead(_adc_parameters.pinout.teensy_precharge_sense_pin);
}



volt ADCInterface::read_hv_plus_out_ok_voltage()
{
    volt data = static_cast<float>(analogRead(_adc_parameters.pinout.teensy_hv_plus_out_ok_pin)) * _adc_parameters.conversions.std_5V_to_3V3_conversion_factor;
    return data;
}

volt ADCInterface::read_main_ok_voltage()
{
    volt data = static_cast<float>(analogRead(_adc_parameters.pinout.teensy_main_ok_pin)) * _adc_parameters.conversions.std_5V_to_3V3_conversion_factor;
    return data;
}

volt ADCInterface::read_main_under_threshold_voltage()
{
    volt data =
        static_cast<float>(analogRead(_adc_parameters.pinout.teensy_main_under_thresh_pin)) * _adc_parameters.conversions.std_5V_to_3V3_conversion_factor;
    return data;
}

volt ADCInterface::read_precharge_under_threshold_voltage()
{
    volt data =
        static_cast<float>(analogRead(_adc_parameters.pinout.teensy_precharge_under_thresh_pin)) * _adc_parameters.conversions.std_5V_to_3V3_conversion_factor;
    return data;
}

volt ADCInterface::read_ts_out_filtered()
{
    // 3.3 V for pin voltage cap. and 4095 for bit resolution
    volt data = static_cast<float>(analogRead(_adc_parameters.pinout.teensy_ts_out_filtered_pin)) * _adc_parameters.conversions.pack_and_ts_out_conv_factor;
    return data;
}

volt ADCInterface::read_pack_out_filtered()
{
    volt data = static_cast<float>(analogRead(_adc_parameters.pinout.teensy_pack_out_filtered_pin)) * _adc_parameters.conversions.pack_and_ts_out_conv_factor;
    return data;
}

volt ADCInterface::read_bspd_current()
{
    // 3.3 V for pin voltage cap. and 4095 for bit resolution
    volt data = static_cast<float>(analogRead(_adc_parameters.pinout.teensy_bspd_current_pin))
                * _adc_parameters.conversions.bspd_current_conv_factor; //((24.16 / 5.0) * (4.3 / 36.0));
    return data;
}

float ADCInterface::read_iso_pack()
{
    return _max114x_instance.getLastSampleConverted(_adc_parameters.channels.iso_pack_n_channel);
}

float ADCInterface::read_pack_voltage_sense()
{
    return _max114x_instance.getLastSampleConverted(_adc_parameters.channels.pack_voltage_sense_channel);
}

float ADCInterface::read_shunt_current()
{
    return _max114x_instance.getLastSampleConverted(_adc_parameters.channels.shunt_current_out_channel);
}

float ADCInterface::read_differential_shunt_current()
{
    return _max114x_instance.getLastSampleConverted(_adc_parameters.channels.shunt_current_p_channel);
}

const ADCInterfaceParams_s& ADCInterface::get_adc_params() const
{
    return _adc_parameters;
}

bool ADCInterface::is_in_imd_startup_period() const
{
    return _in_imd_startup_period;
}