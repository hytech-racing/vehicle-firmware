#include "ADCInterface.hpp"

std::array<float, vcf_adc_default_parameters::NUM_CHANNELS> ADCInterface::_adcScales()
{
    std::array<float, vcf_adc_default_parameters::NUM_CHANNELS> scales = {};
    const auto& channels = _adc_parameters.channels;
    const auto& s = _adc_parameters.scales;

    scales[channels.shdn_A_channel] = s.shdn_A_scale;
    scales[channels.shdn_B_channel] = s.shdn_B_scale;
    scales[channels.shdn_D_channel] = s.shdn_D_scale;
    scales[channels.shdn_F_channel] = s.shdn_F_scale;
    scales[channels.shdn_G_channel] = s.shdn_G_scale;
    scales[channels.shdn_H_channel] = s.shdn_H_scale;
    scales[channels.strain_gauge_1_channel] = s.strain_gauge_1_scale;
    scales[channels.strain_gauge_2_channel] = s.strain_gauge_2_scale;
    scales[channels.strain_gauge_3_channel] = s.strain_gauge_3_scale;
    scales[channels.strain_gauge_4_channel] = s.strain_gauge_4_scale;
    scales[channels.strain_gauge_5_channel] = s.strain_gauge_5_scale;
    scales[channels.fl_load_cell_channel] = s.fl_load_cell_scale;
    scales[channels.fr_load_cell_channel] = s.fr_load_cell_scale;
    scales[channels.track_dist_1_channel] = s.track_dist_1_scale;
    scales[channels.track_dist_2_channel] = s.track_dist_2_scale;
    scales[channels.track_temp_channel] = s.track_temp_scale;

    return scales;
}

std::array<float, vcf_adc_default_parameters::NUM_CHANNELS> ADCInterface::_adcOffsets()
{
    std::array<float, vcf_adc_default_parameters::NUM_CHANNELS> offsets = {};
    const auto& channels = _adc_parameters.channels;
    const auto& o = _adc_parameters.offsets;

    offsets[channels.shdn_A_channel] = o.shdn_A_offset;
    offsets[channels.shdn_B_channel] = o.shdn_B_offset;
    offsets[channels.shdn_D_channel] = o.shdn_D_offset;
    offsets[channels.shdn_F_channel] = o.shdn_F_offset;
    offsets[channels.shdn_G_channel] = o.shdn_G_offset;
    offsets[channels.shdn_H_channel] = o.shdn_H_offset;
    offsets[channels.strain_gauge_1_channel] = o.strain_gauge_1_offset;
    offsets[channels.strain_gauge_2_channel] = o.strain_gauge_2_offset;
    offsets[channels.strain_gauge_3_channel] = o.strain_gauge_3_offset;
    offsets[channels.strain_gauge_4_channel] = o.strain_gauge_4_offset;
    offsets[channels.strain_gauge_5_channel] = o.strain_gauge_5_offset;
    offsets[channels.fl_load_cell_channel] = o.fl_load_cell_offset;
    offsets[channels.fr_load_cell_channel] = o.fr_load_cell_offset;
    offsets[channels.track_dist_1_channel] = o.track_dist_1_offset;
    offsets[channels.track_dist_2_channel] = o.track_dist_2_offset;
    offsets[channels.track_temp_channel] = o.track_temp_offset;

    return offsets;
}

void ADCInterface::init()
{
    const auto& channels = _adc_parameters.channels;
    const uint8_t teensy_pins[] = {
        channels.brake_load_cell_channel,
        channels.shdn_E_channel,
        channels.fl_suspot_channel,
        channels.fr_suspot_channel,
        channels.ebs_pressure_1_channel,
        channels.ebs_pressure_2_channel,
        channels.fl_brake_pressure_channel,
        channels.fr_brake_pressure_channel,
        channels.analog_steering_1_channel,
        channels.analog_steering_2_channel,
        channels.accel_1_channel,
        channels.accel_2_channel,
        channels.brake_high_channel,
    };
    for (const uint8_t teensy_pin : teensy_pins)
    {
        pinMode(teensy_pin, INPUT);
    }
    analogReadResolution(vcf_adc_default_parameters::TEENSY_ADC_RESOLUTION_BITS);

    _adc.init();
}

void ADCInterface::tickTeensy()
{
    const auto& channels = _adc_parameters.channels;
    const auto& scales = _adc_parameters.scales;
    const auto& offsets = _adc_parameters.offsets;

    _teensy_reads.shdn_E = _readTeensyPin(channels.shdn_E_channel, scales.shdn_E_scale, offsets.shdn_E_offset);
    _teensy_reads.fl_suspot = _readTeensyPin(channels.fl_suspot_channel, scales.fl_suspot_scale, offsets.fl_suspot_offset);
    _teensy_reads.fr_suspot = _readTeensyPin(channels.fr_suspot_channel, scales.fr_suspot_scale, offsets.fr_suspot_offset);
    _teensy_reads.ebs_pressure_1 = _readTeensyPin(channels.ebs_pressure_1_channel, scales.ebs_pressure_1_scale, offsets.ebs_pressure_1_offset);
    _teensy_reads.ebs_pressure_2 = _readTeensyPin(channels.ebs_pressure_2_channel, scales.ebs_pressure_2_scale, offsets.ebs_pressure_2_offset);
    _teensy_reads.fl_brake_pressure = _readTeensyPin(channels.fl_brake_pressure_channel, scales.fl_brake_pressure_scale, offsets.fl_brake_pressure_offset);
    _teensy_reads.fr_brake_pressure = _readTeensyPin(channels.fr_brake_pressure_channel, scales.fr_brake_pressure_scale, offsets.fr_brake_pressure_offset);
    _teensy_reads.analog_steering_1 = _readTeensyPin(channels.analog_steering_1_channel, scales.analog_steering_1_scale, offsets.analog_steering_1_offset);
    _teensy_reads.analog_steering_2 = _readTeensyPin(channels.analog_steering_2_channel, scales.analog_steering_2_scale, offsets.analog_steering_2_offset);
    _teensy_reads.accel_1 = _readTeensyPin(channels.accel_1_channel, scales.accel_1_scale, offsets.accel_1_offset);
    _teensy_reads.accel_2 = _readTeensyPin(channels.accel_2_channel, scales.accel_2_scale, offsets.accel_2_offset);
    _teensy_reads.brake_load_cell = _readTeensyPin(channels.brake_load_cell_channel, scales.brake_load_cell_scale, offsets.brake_load_cell_offset);
    _teensy_reads.brake_high = (digitalRead(channels.brake_high_channel) == HIGH);
}

/* -------------------- Teensy reads -------------------- */

AnalogConversion_s ADCInterface::getShdnE() { return _teensy_reads.shdn_E; }
AnalogConversion_s ADCInterface::getFLSuspot() { return _teensy_reads.fl_suspot; }
AnalogConversion_s ADCInterface::getFRSuspot() { return _teensy_reads.fr_suspot; }
AnalogConversion_s ADCInterface::getEBSPressure1() { return _teensy_reads.ebs_pressure_1; }
AnalogConversion_s ADCInterface::getEBSPressure2() { return _teensy_reads.ebs_pressure_2; }
AnalogConversion_s ADCInterface::getFLBrakePressure() { return _teensy_reads.fl_brake_pressure; }
AnalogConversion_s ADCInterface::getFRBrakePressure() { return _teensy_reads.fr_brake_pressure; }
AnalogConversion_s ADCInterface::getAnalogSteering1() { return _teensy_reads.analog_steering_1; }
AnalogConversion_s ADCInterface::getAnalogSteering2() { return _teensy_reads.analog_steering_2; }
AnalogConversion_s ADCInterface::getAccel1() { return _teensy_reads.accel_1; }
AnalogConversion_s ADCInterface::getAccel2() { return _teensy_reads.accel_2; }
AnalogConversion_s ADCInterface::getBrakeLoadCell() { return _teensy_reads.brake_load_cell; }
bool ADCInterface::isBrakeHigh() { return _teensy_reads.brake_high; }

/* -------------------- Shutdown senses (ADC) -------------------- */

AnalogConversion_s ADCInterface::getShdnA() { return _adc.get().conversions[_adc_parameters.channels.shdn_A_channel]; }
AnalogConversion_s ADCInterface::getShdnB() { return _adc.get().conversions[_adc_parameters.channels.shdn_B_channel]; }
AnalogConversion_s ADCInterface::getShdnD() { return _adc.get().conversions[_adc_parameters.channels.shdn_D_channel]; }
AnalogConversion_s ADCInterface::getShdnF() { return _adc.get().conversions[_adc_parameters.channels.shdn_F_channel]; }
AnalogConversion_s ADCInterface::getShdnG() { return _adc.get().conversions[_adc_parameters.channels.shdn_G_channel]; }
AnalogConversion_s ADCInterface::getShdnH() { return _adc.get().conversions[_adc_parameters.channels.shdn_H_channel]; }

/* -------------------- Strain gauges (ADC) -------------------- */

AnalogConversion_s ADCInterface::getStrainGauge1() { return _adc.get().conversions[_adc_parameters.channels.strain_gauge_1_channel]; }
AnalogConversion_s ADCInterface::getStrainGauge2() { return _adc.get().conversions[_adc_parameters.channels.strain_gauge_2_channel]; }
AnalogConversion_s ADCInterface::getStrainGauge3() { return _adc.get().conversions[_adc_parameters.channels.strain_gauge_3_channel]; }
AnalogConversion_s ADCInterface::getStrainGauge4() { return _adc.get().conversions[_adc_parameters.channels.strain_gauge_4_channel]; }
AnalogConversion_s ADCInterface::getStrainGauge5() { return _adc.get().conversions[_adc_parameters.channels.strain_gauge_5_channel]; }

/* -------------------- Load cells (ADC) -------------------- */

AnalogConversion_s ADCInterface::getFLLoadCell() { return _adc.get().conversions[_adc_parameters.channels.fl_load_cell_channel]; }
AnalogConversion_s ADCInterface::getFRLoadCell() { return _adc.get().conversions[_adc_parameters.channels.fr_load_cell_channel]; }

/* -------------------- Track sensors (ADC) -------------------- */

AnalogConversion_s ADCInterface::getTrackDist1() { return _adc.get().conversions[_adc_parameters.channels.track_dist_1_channel]; }
AnalogConversion_s ADCInterface::getTrackDist2() { return _adc.get().conversions[_adc_parameters.channels.track_dist_2_channel]; }
AnalogConversion_s ADCInterface::getTrackTemp() { return _adc.get().conversions[_adc_parameters.channels.track_temp_channel]; }

/* -------------------- Filtering -------------------- */

void ADCInterface::updateFilteredValues(float alpha)
{
    _fl_load_cell_filtered = _applyIIRFilter(alpha, _fl_load_cell_filtered, getFLLoadCell().conversion);
    _fr_load_cell_filtered = _applyIIRFilter(alpha, _fr_load_cell_filtered, getFRLoadCell().conversion);
}

float ADCInterface::getFilteredFLLoadCell()
{
    return _fl_load_cell_filtered;
}

float ADCInterface::getFilteredFRLoadCell()
{
    return _fr_load_cell_filtered;
}

AnalogConversion_s ADCInterface::_readTeensyPin(uint8_t pin, float scale, float offset)
{
    const int raw = analogRead(pin);
    return {raw, (static_cast<float>(raw) * scale) + offset, AnalogSensorStatus_e::ANALOG_SENSOR_GOOD};
}

float ADCInterface::_applyIIRFilter(float alpha, float prev_value, float new_value)
{
    return (alpha * new_value) + (1 - alpha) * (prev_value);
}
