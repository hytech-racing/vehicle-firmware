#include "ADCInterface.hpp"

#include <math.h>

std::array<float, vcr_adc_default_parameters::NUM_CHANNELS> ADCInterface::_adcScales()
{
    std::array<float, vcr_adc_default_parameters::NUM_CHANNELS> scales = {};
    const auto& channels = _adc_parameters.channels;
    const auto& s = _adc_parameters.scales;

    scales[channels.inv_coolant_1_channel] = s.inv_coolant_1_scale;
    scales[channels.inv_coolant_2_channel] = s.inv_coolant_2_scale;
    scales[channels.motor_coolant_1_channel] = s.motor_coolant_1_scale;
    scales[channels.motor_coolant_2_channel] = s.motor_coolant_2_scale;
    scales[channels.rl_load_cell_channel] = s.rl_load_cell_scale;
    scales[channels.rl_sus_pot_channel] = s.rl_sus_pot_scale;
    scales[channels.rr_sus_pot_channel] = s.rr_sus_pot_scale;
    scales[channels.rr_load_cell_channel] = s.rr_load_cell_scale;
    scales[channels.shdn_L_channel] = s.shdn_L_scale;
    scales[channels.shdn_K_channel] = s.shdn_K_scale;
    scales[channels.shdn_J_channel] = s.shdn_J_scale;
    scales[channels.shdn_I_channel] = s.shdn_I_scale;
    scales[channels.shdn_H_channel] = s.shdn_H_scale;
    scales[channels.thermistor_0_channel] = s.thermistor_0_scale;
    scales[channels.thermistor_1_channel] = s.thermistor_1_scale;
    scales[channels.thermistor_2_channel] = s.thermistor_2_scale;

    return scales;
}

std::array<float, vcr_adc_default_parameters::NUM_CHANNELS> ADCInterface::_adcOffsets()
{
    std::array<float, vcr_adc_default_parameters::NUM_CHANNELS> offsets = {};
    const auto& channels = _adc_parameters.channels;
    const auto& o = _adc_parameters.offsets;

    offsets[channels.inv_coolant_1_channel] = o.inv_coolant_1_offset;
    offsets[channels.inv_coolant_2_channel] = o.inv_coolant_2_offset;
    offsets[channels.motor_coolant_1_channel] = o.motor_coolant_1_offset;
    offsets[channels.motor_coolant_2_channel] = o.motor_coolant_2_offset;
    offsets[channels.rl_load_cell_channel] = o.rl_load_cell_offset;
    offsets[channels.rl_sus_pot_channel] = o.rl_sus_pot_offset;
    offsets[channels.rr_sus_pot_channel] = o.rr_sus_pot_offset;
    offsets[channels.rr_load_cell_channel] = o.rr_load_cell_offset;
    offsets[channels.shdn_L_channel] = o.shdn_L_offset;
    offsets[channels.shdn_K_channel] = o.shdn_K_offset;
    offsets[channels.shdn_J_channel] = o.shdn_J_offset;
    offsets[channels.shdn_I_channel] = o.shdn_I_offset;
    offsets[channels.shdn_H_channel] = o.shdn_H_offset;
    offsets[channels.thermistor_0_channel] = o.thermistor_0_offset;
    offsets[channels.thermistor_1_channel] = o.thermistor_1_offset;
    offsets[channels.thermistor_2_channel] = o.thermistor_2_offset;

    return offsets;
}

AnalogConversion_s ADCInterface::_getChannel(uint8_t channel) const
{
    return _adc.get().conversions[channel];
}

void ADCInterface::init()
{
    const auto& channels = _adc_parameters.channels;
    const uint8_t teensy_pins[] = {
        channels.shdn_vcr_ok_channel,
        channels.bms_ok_channel,
        channels.imd_ok_channel,
        channels.bspd_ok_channel,
        channels.thermistor_3_channel,
    };
    for (const uint8_t teensy_pin : teensy_pins)
    {
        pinMode(teensy_pin, INPUT);
    }
    analogReadResolution(vcr_adc_default_parameters::TEENSY_ADC_RESOLUTION_BITS);

    _adc.init();
}

void ADCInterface::tickTeensy()
{
    const auto& channels = _adc_parameters.channels;
    const auto& scales = _adc_parameters.scales;
    const auto& offsets = _adc_parameters.offsets;

    _teensy_reads.shdn_vcr_ok = _readTeensyPin(channels.shdn_vcr_ok_channel, scales.shdn_vcr_ok_scale, offsets.shdn_vcr_ok_offset);
    _teensy_reads.bms_ok = _readTeensyPin(channels.bms_ok_channel, scales.bms_ok_scale, offsets.bms_ok_offset);
    _teensy_reads.imd_ok = _readTeensyPin(channels.imd_ok_channel, scales.imd_ok_scale, offsets.imd_ok_offset);
    _teensy_reads.bspd_ok = _readTeensyPin(channels.bspd_ok_channel, scales.bspd_ok_scale, offsets.bspd_ok_offset);
    _teensy_reads.thermistor_3 = _readTeensyPin(channels.thermistor_3_channel, scales.thermistor_3_scale, offsets.thermistor_3_offset);
}

/* -------------------- Teensy reads -------------------- */
AnalogConversion_s ADCInterface::getShdnVCROk() const { return _teensy_reads.shdn_vcr_ok; }
AnalogConversion_s ADCInterface::getBMSOk() const { return _teensy_reads.bms_ok; }
AnalogConversion_s ADCInterface::getIMDOk() const { return _teensy_reads.imd_ok; }
AnalogConversion_s ADCInterface::getBSPDOk() const { return _teensy_reads.bspd_ok; }
AnalogConversion_s ADCInterface::getThermistor3() const { return _teensy_reads.thermistor_3; }

/* -------------------- Coolant temps (ADC) -------------------- */
AnalogConversion_s ADCInterface::getInvCoolant1() const { return _getChannel(_adc_parameters.channels.inv_coolant_1_channel); }
AnalogConversion_s ADCInterface::getInvCoolant2() const { return _getChannel(_adc_parameters.channels.inv_coolant_2_channel); }
AnalogConversion_s ADCInterface::getMotorCoolant1() const { return _getChannel(_adc_parameters.channels.motor_coolant_1_channel); }
AnalogConversion_s ADCInterface::getMotorCoolant2() const { return _getChannel(_adc_parameters.channels.motor_coolant_2_channel); }

/* -------------------- Load cells / sus pots (ADC) -------------------- */
AnalogConversion_s ADCInterface::getRLLoadCell() const { return _getChannel(_adc_parameters.channels.rl_load_cell_channel); }
AnalogConversion_s ADCInterface::getRRLoadCell() const { return _getChannel(_adc_parameters.channels.rr_load_cell_channel); }
AnalogConversion_s ADCInterface::getRLSusPot() const { return _getChannel(_adc_parameters.channels.rl_sus_pot_channel); }
AnalogConversion_s ADCInterface::getRRSusPot() const { return _getChannel(_adc_parameters.channels.rr_sus_pot_channel); }

/* -------------------- Shutdown senses (ADC) -------------------- */
AnalogConversion_s ADCInterface::getShdnH() const { return _getChannel(_adc_parameters.channels.shdn_H_channel); }
AnalogConversion_s ADCInterface::getShdnI() const { return _getChannel(_adc_parameters.channels.shdn_I_channel); }
AnalogConversion_s ADCInterface::getShdnJ() const { return _getChannel(_adc_parameters.channels.shdn_J_channel); }
AnalogConversion_s ADCInterface::getShdnK() const { return _getChannel(_adc_parameters.channels.shdn_K_channel); }
AnalogConversion_s ADCInterface::getShdnL() const { return _getChannel(_adc_parameters.channels.shdn_L_channel); }

/* -------------------- Thermistors -------------------- */
AnalogConversion_s ADCInterface::getThermistor0() const { return _getChannel(_adc_parameters.channels.thermistor_0_channel); }
AnalogConversion_s ADCInterface::getThermistor1() const { return _getChannel(_adc_parameters.channels.thermistor_1_channel); }
AnalogConversion_s ADCInterface::getThermistor2() const { return _getChannel(_adc_parameters.channels.thermistor_2_channel); }

float ADCInterface::getThermistorDegreesC(int n) const
{
    // TODO: thermistor_temp_scale/offset were fit to MCP3208 counts (3.3 V). THERMISTOR_0-2 are now ADS7953 counts (0 - 5 V)
    //       and THERMISTOR_3 is Teensy analogRead() counts (3.3 V), so the fit needs re-checking for each.
    int thermistor_reading;
    switch (n)
    {
    case 0:
        thermistor_reading = getThermistor0().raw;
        break;
    case 1:
        thermistor_reading = getThermistor1().raw;
        break;
    case 2:
        thermistor_reading = getThermistor2().raw;
        break;
    case 3:
        thermistor_reading = getThermistor3().raw;
        break;
    default:
        return -1.0f; // denotes an invalid thermistor number
    }

    return _adc_parameters.offsets.thermistor_temp_offset + (_adc_parameters.scales.thermistor_temp_scale * logf(static_cast<float>(thermistor_reading)));
}

/* -------------------- Filtering -------------------- */
void ADCInterface::updateFilteredValues(float alpha)
{
    _rl_load_cell_filtered = _applyIIRFilter(alpha, _rl_load_cell_filtered, getRLLoadCell().conversion);
    _rr_load_cell_filtered = _applyIIRFilter(alpha, _rr_load_cell_filtered, getRRLoadCell().conversion);
    _rl_sus_pot_filtered = _applyIIRFilter(alpha, _rl_sus_pot_filtered, getRLSusPot().conversion);
    _rr_sus_pot_filtered = _applyIIRFilter(alpha, _rr_sus_pot_filtered, getRRSusPot().conversion);
}

float ADCInterface::getFilteredRLLoadCell() const { return _rl_load_cell_filtered; }
float ADCInterface::getFilteredRRLoadCell() const { return _rr_load_cell_filtered; }
float ADCInterface::getFilteredRLSusPot() const { return _rl_sus_pot_filtered; }
float ADCInterface::getFilteredRRSusPot() const { return _rr_sus_pot_filtered; }

/* -------------------- Helpers -------------------- */
AnalogConversion_s ADCInterface::_readTeensyPin(uint8_t pin, float scale, float offset)
{
    const int raw = analogRead(pin);
    return {raw, (static_cast<float>(raw) * scale) + offset, AnalogSensorStatus_e::ANALOG_SENSOR_GOOD};
}

float ADCInterface::_applyIIRFilter(float alpha, float prev_value, float new_value)
{
    return (alpha * new_value) + (1.0f - alpha) * prev_value;
}
