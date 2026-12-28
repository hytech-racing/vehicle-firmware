#include "FlowmeterInterface.hpp"


void FlowmeterInterface::init()
{
    const pin flowmeter_pin = _flowmeter_parameters.flowmeter_pin;
    pinMode(flowmeter_pin, INPUT);
    *portControlRegister(flowmeter_pin) |= IOMUXC_PAD_HYS; // enable hystersis on this pin
    attachInterrupt(digitalPinToInterrupt(flowmeter_pin), _countPulseISR, RISING);
}

void FlowmeterInterface::tick(uint32_t curr_micros)
{
    // Read the ISR-owned count and timestamp together so they belong to the same pulse.
    noInterrupts();
    const uint32_t pulse_count = _pulse_count;
    const uint32_t last_pulse_micros = _last_pulse_micros;
    interrupts();

    _flowmeter_data.total_pulses = pulse_count;

    // Need one pulse to start timing from.
    if (!_has_baseline)
    {
        if (pulse_count > 0)
        {
            _prev_pulse_count = pulse_count;
            _prev_pulse_micros = last_pulse_micros;
            _has_baseline = true;
        }
        _setPulseFrequency(0.0f);
        return;
    }

    const uint32_t new_pulses = pulse_count - _prev_pulse_count;
    if (new_pulses > 0)
    {
        const uint32_t elapsed_micros = last_pulse_micros - _prev_pulse_micros;
        if (elapsed_micros > 0)
        {
            _setPulseFrequency(static_cast<float>(new_pulses) * flowmeter_default_parameters::MICROS_PER_SECOND / static_cast<float>(elapsed_micros));
        }
        _prev_pulse_count = pulse_count;
        _prev_pulse_micros = last_pulse_micros;
    }
    else if ((curr_micros - _prev_pulse_micros) > _flowmeter_parameters.no_flow_timeout_us)
    {
        _setPulseFrequency(0.0f);
        _has_baseline = false; // restart timing from the next pulse
    }
}

void FlowmeterInterface::_countPulseISR()
{
    // The ISR is static since attachInterrupt() needs a plain void (*)(), so it reaches the object through the singleton.
    FlowmeterInterface &flowmeter = FlowmeterInterfaceInstance::instance();
    flowmeter._pulse_count = flowmeter._pulse_count + 1;
    flowmeter._last_pulse_micros = micros();
}

void FlowmeterInterface::_setPulseFrequency(float pulse_frequency_hz)
{
    _flowmeter_data.pulse_frequency_hz = pulse_frequency_hz;
    _flowmeter_data.flow_gpm = pulse_frequency_hz * flowmeter_default_parameters::SECONDS_PER_MINUTE / _flowmeter_parameters.pulses_per_gallon;
    _flowmeter_data.flow_lpm = _flowmeter_data.flow_gpm * flowmeter_default_parameters::LITERS_PER_GALLON;
}
