#ifndef FLOWMETER_INTERFACE_HPP
#define FLOWMETER_INTERFACE_HPP

/* ETL Library */
#include <etl/singleton.h>

/* External Includes */
#include <Arduino.h>

using pin = uint8_t;

/**
 * This interface is for Powertrains Coolant flowmeter:
 *
 * - Output: Square wave, frequency proportional to flow rate.
 * - K-factor: 2840 pulses / gallon (750 pulses / liter).
 */
namespace flowmeter_default_parameters
{
	constexpr float PULSES_PER_GALLON = 2840.0f; // BV2000-TRN-350-B K-factor
	constexpr float PULSES_PER_LITER = 750.0f;   // BV2000-TRN-350-B K-factor
	constexpr float LITERS_PER_GALLON = 3.785411784;
	constexpr float SECONDS_PER_MINUTE = 60.0f;
	constexpr float MICROS_PER_SECOND = 1'000'000.0f;
	constexpr uint32_t NO_FLOW_TIMEOUT_US = 500'000; // no pulse for 500 ms -> report 0
} // namespace flowmeter_default_parameters

struct FlowmeterInterfaceParams_s
{
	pin flowmeter_pin;
	float pulses_per_gallon;     // K-factor of the meter
	uint32_t no_flow_timeout_us; // no pulse for this long -> flow rate = 0
};

/**
 * @brief Latest flowmeter readings
 */
struct FlowmeterReadings_s
{
	float pulse_frequency_hz;
	float flow_gpm;
	float flow_lpm;
	uint32_t total_pulses; // since init()
};

class FlowmeterInterface
{
  public:
	FlowmeterInterface(pin flowmeter_pin,
					float pulses_per_gallon = flowmeter_default_parameters::PULSES_PER_GALLON,
					uint32_t no_flow_timeout_us = flowmeter_default_parameters::NO_FLOW_TIMEOUT_US)
		: _flowmeter_parameters{flowmeter_pin, pulses_per_gallon, no_flow_timeout_us} {};

	/**
	 * @brief Sets the pin to INPUT (with hysteresis) and attaches the rising-edge interrupt.
	 */
	void init();

	/**
	 * @brief Updates the flow rate from the pulses counted since the last tick. Call periodically.
	 * @param curr_micros current time from micros()
	 */
	void tick(uint32_t curr_micros);

	/**
	 * @return Latest pulse frequency in Hz (0 if no flow)
	 */
	float getPulseFrequencyHz() const { return _flowmeter_data.pulse_frequency_hz; }

	float getFlowGPM() const { return _flowmeter_data.flow_gpm; }

	float getFlowLPM() const { return _flowmeter_data.flow_lpm; }

	const FlowmeterReadings_s &getData() const { return _flowmeter_data; }

	const FlowmeterInterfaceParams_s &getFlowmeterParams() const { return _flowmeter_parameters; }

  private:
	const FlowmeterInterfaceParams_s _flowmeter_parameters = {};
	FlowmeterReadings_s _flowmeter_data = {};

	bool _has_baseline = false;
	uint32_t _prev_pulse_count = 0;
	uint32_t _prev_pulse_micros = 0;

	// Written by the ISR, read in tick()
	volatile uint32_t _pulse_count = 0;
	volatile uint32_t _last_pulse_micros = 0;

	/**
	 * @brief ISR on every rising edge: counts the pulse and timestamps it
	 */
	static void _countPulseISR();

	/**
	 * @brief Sets the frequency and the flow rates derived from it
	 */
	void _setPulseFrequency(float pulse_frequency_hz);
};

using FlowmeterInterfaceInstance = etl::singleton<FlowmeterInterface>;

#endif // FLOWMETER_INTERFACE_HPP
