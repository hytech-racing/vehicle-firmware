#include "PedalsSystem.hpp"


void PedalsSystem::evaluatePedals(PedalSensorData_s pedals_data, unsigned long curr_millis)
{
    // pedals_data is populated by the ADCInterface
    uint16_t apps_1_reading_counts = pedals_data.accel_1;
    uint16_t apps_2_reading_counts = pedals_data.accel_2;
    uint16_t brake_loadcell_reading_counts = pedals_data.brake_load_cell;

    float apps_1_reading_pedal_travel = _convertRawCountsToPedalTravelPercentage(apps_1_reading_counts,
                                                                                _pedal_system_params.accel_pedal_params.apps_1_min_pedal_travel_counts,
                                                                                _pedal_system_params.accel_pedal_params.apps_1_max_pedal_travel_counts);
    float apps_2_reading_pedal_travel = _convertRawCountsToPedalTravelPercentage(apps_2_reading_counts,
                                                                                _pedal_system_params.accel_pedal_params.apps_2_min_pedal_travel_counts,
                                                                                _pedal_system_params.accel_pedal_params.apps_2_max_pedal_travel_counts);

    _system_data.is_accel_pedal_implausible = _isAccelPedalImplausible(apps_1_reading_pedal_travel,
                                                                        apps_2_reading_pedal_travel,
                                                                        apps_1_reading_counts,
                                                                        apps_2_reading_counts,
                                                                        _pedal_system_params.accel_pedal_params);

    // NOTE: accel deadzone is removed in _calcOverallAccelPedalPercentage()
    float accel_pedal_travel_percent = _calcOverallAccelPedalPercentage(apps_1_reading_pedal_travel, apps_2_reading_pedal_travel, _pedal_system_params.accel_pedal_params);
    _system_data.accel_percent = accel_pedal_travel_percent; // already clamped to 0-1 by _removeDeadzone()

    float brake_pedal_travel_percent = _removeDeadzone(_convertRawCountsToPedalTravelPercentage(brake_loadcell_reading_counts,
                                                                                                _pedal_system_params.brake_pedal_params.min_brake,
                                                                                                _pedal_system_params.brake_pedal_params.max_brake),
                                                                                                _pedal_system_params.brake_pedal_params.deadzone_margin);
    _system_data.brake_percent = brake_pedal_travel_percent; // already clamped to 0-1 by _removeDeadzone()


    bool is_accel_pedal_pressed = accel_pedal_travel_percent > _pedal_system_params.accel_pedal_params.activation_threshold_percentage;
    bool is_brake_pedal_pressed = brake_pedal_travel_percent > _pedal_system_params.brake_pedal_params.activation_threshold_percentage;

    bool is_mech_brake_active = brake_pedal_travel_percent >= _pedal_system_params.brake_pedal_params.mechanical_activation_percentage;

    _system_data.is_accel_pressed = is_accel_pedal_pressed;
    _system_data.is_brake_pressed = is_brake_pedal_pressed;
    _system_data.is_mech_brake_active = is_mech_brake_active;
    // APPS / brake pedal plausibility check (EV.4.7): uses the rules 25% accel threshold, not the accel activation threshold.
    bool is_accel_over_brake_plausibility_limit = accel_pedal_travel_percent > pedals_system_default_params::APPS_BRAKE_PLAUSIBILITY_ACCEL_PERCENT;
    _system_data.brake_and_accel_pressed_implausibility_high = is_accel_over_brake_plausibility_limit && _system_data.is_mech_brake_active;

    // Single brake load cell: there is no second sensor to compare against, so the brake is implausible when the load cell is
    // out of its electrical range, or when BSPD says the driver is braking hard but the load cell reads (almost) nothing.
    bool is_brake_pedal_oor = _isSensorOutOfElectricalRange(brake_loadcell_reading_counts);
    bool brake_high_mismatch = pedals_data.brake_high && (brake_pedal_travel_percent < _pedal_system_params.brake_pedal_params.brake_high_plausibility_percentage);
    _system_data.brake_is_implausible = is_brake_pedal_oor || brake_high_mismatch;

    bool is_accel_pedal_oor = (_isSensorOutOfElectricalRange(apps_1_reading_counts) || _isSensorOutOfElectricalRange(apps_2_reading_counts));

    bool is_any_implausibility_present = (_system_data.is_accel_pedal_implausible
                                        || _system_data.brake_and_accel_pressed_implausibility_high
                                        || _system_data.brake_is_implausible
                                        || is_accel_pedal_oor);

    if (is_any_implausibility_present && !_is_implausibility_timer_running)
    {
        _implausibility_start_time = curr_millis;
        _is_implausibility_timer_running = true;
    } else if ((!is_any_implausibility_present) && ((_system_data.accel_percent <= _pedal_system_params.acceleration_percent_limit)))
    {
        _is_implausibility_timer_running = false;
    }

    if (is_any_implausibility_present)
    {
        _implausibility_occured = true;
    } else if (_implausibility_occured && _system_data.accel_percent <= _pedal_system_params.acceleration_percent_limit)
    {
        _implausibility_occured = false;
    }

    _system_data.implausibility_has_exceeded_max_duration = _isMaxDurationOfImplausibilityExceeded(curr_millis);

    _system_data.accel_percent = (_implausibility_occured) ? 0 : _system_data.accel_percent;
    _system_data.brake_percent = (is_brake_pedal_oor) ? 0 : _system_data.brake_percent;

    return;
}

void PedalsSystem::updateObservedPedalLimits(const PedalSensorData_s& curr_values)
{
    min_observed_accel_1 = std::min(min_observed_accel_1, curr_values.accel_1);
    max_observed_accel_1 = std::max(max_observed_accel_1, curr_values.accel_1);
    min_observed_accel_2 = std::min(min_observed_accel_2, curr_values.accel_2);
    max_observed_accel_2 = std::max(max_observed_accel_2, curr_values.accel_2);
    min_observed_brake = std::min(min_observed_brake, curr_values.brake_load_cell);
    max_observed_brake = std::max(max_observed_brake, curr_values.brake_load_cell);
}

bool PedalsSystem::recalibrateMinMax(const PedalSensorData_s& curr_values)
{
    // Only apply a sensor's calibration if it was pressed through its travel. Otherwise its span is a few counts of noise.
    const auto has_valid_span = [](uint16_t min_observed, uint16_t max_observed) {
        return (max_observed >= min_observed) && ((max_observed - min_observed) >= pedals_system_default_params::MIN_CALIBRATION_SPAN_COUNTS);
    };
    const bool is_accel_span_valid = has_valid_span(min_observed_accel_1, max_observed_accel_1) && has_valid_span(min_observed_accel_2, max_observed_accel_2);
    const bool is_brake_span_valid = has_valid_span(min_observed_brake, max_observed_brake);

    if (is_accel_span_valid)
    {
        // If pedal is near 0% travel and is closer to the observed max, then this sensor is a negative coefficient.
        bool is_accel_1_flipped = std::abs((int)curr_values.accel_1 - (int)max_observed_accel_1) < std::abs((int)curr_values.accel_1 - (int)min_observed_accel_1);
        bool is_accel_2_flipped = std::abs((int)curr_values.accel_2 - (int)max_observed_accel_2) < std::abs((int)curr_values.accel_2 - (int)min_observed_accel_2);

        _pedal_system_params.accel_pedal_params.apps_1_min_pedal_travel_counts = is_accel_1_flipped ? max_observed_accel_1 : min_observed_accel_1;
        _pedal_system_params.accel_pedal_params.apps_1_max_pedal_travel_counts = is_accel_1_flipped ? min_observed_accel_1 : max_observed_accel_1;
        _pedal_system_params.accel_pedal_params.apps_2_min_pedal_travel_counts = is_accel_2_flipped ? max_observed_accel_2 : min_observed_accel_2;
        _pedal_system_params.accel_pedal_params.apps_2_max_pedal_travel_counts = is_accel_2_flipped ? min_observed_accel_2 : max_observed_accel_2;
    }

    if (is_brake_span_valid)
    {
        // The brake load cell should be mounted so its reading rises with brake force, so no flip check: rest = min, full braking = max.
        _pedal_system_params.brake_pedal_params.min_brake = min_observed_brake;
        _pedal_system_params.brake_pedal_params.max_brake = max_observed_brake;
    }

    return is_accel_span_valid && is_brake_span_valid;
}

float PedalsSystem::_calcOverallAccelPedalPercentage(float apps_1_reading_pedal_travel, float apps_2_reading_pedal_travel, const AccelPedalParams_s& params)
{
    const float divider = 2.0;
    float percent = (apps_1_reading_pedal_travel + apps_2_reading_pedal_travel) / divider;
    return _removeDeadzone(percent, params.deadzone_margin);
}

float PedalsSystem::_convertRawCountsToPedalTravelPercentage(uint16_t curr_sensor_reading_counts,
                                                             uint16_t min_pedal_travel_sensor_reading_counts,
                                                             uint16_t max_pedal_travel_sensor_reading_counts)
{
    const int32_t reading = static_cast<int32_t>(curr_sensor_reading_counts);
    const int32_t min_counts = static_cast<int32_t>(min_pedal_travel_sensor_reading_counts);
    const int32_t max_counts = static_cast<int32_t>(max_pedal_travel_sensor_reading_counts);
    if (max_counts == min_counts)
    {
        return 0.0f; // uncalibrated, avoid dividing by zero
    }

    // Signed: for a negative slope sensor (min > max) both differences are negative and cancel. A reading past rest comes out
    // negative, so it does not count as pressing the pedal.
    return static_cast<float>(reading - min_counts) / static_cast<float>(max_counts - min_counts);
}


bool PedalsSystem::_isMaxDurationOfImplausibilityExceeded(unsigned long curr_millis)
{

    if (_is_implausibility_timer_running)
    {
        return ((curr_millis - _implausibility_start_time) > _pedal_system_params.max_implausibility_duration_ms);
    }
    else
    {
        return false;
    }
}

bool PedalsSystem::_isAccelPedalImplausible(float apps_1_reading_pedal_travel, float apps_2_reading_pedal_travel, uint16_t apps_1_reading_counts,
                                            uint16_t apps_2_reading_counts, const AccelPedalParams_s& params)
{
    bool is_apps_1_outside_calib_range = _isReadingOutsideCalibratedRange(apps_1_reading_counts, params.apps_1_min_pedal_travel_counts,
                                                                        params.apps_1_max_pedal_travel_counts, params.implausibility_margin);
    bool is_apps_2_outside_calib_range = _isReadingOutsideCalibratedRange(apps_2_reading_counts, params.apps_2_min_pedal_travel_counts,
                                                                        params.apps_2_max_pedal_travel_counts, params.implausibility_margin);

    // FSAE T.4.2.4, check if they are within 10% of each other
    bool are_apps_disagreeing = ((::fabs(apps_1_reading_pedal_travel - apps_2_reading_pedal_travel)) > _pedal_system_params.max_implausibility_pedal_travel_percent);

    return is_apps_1_outside_calib_range || is_apps_2_outside_calib_range || are_apps_disagreeing;
}

bool PedalsSystem::_isReadingOutsideCalibratedRange(uint16_t curr_sensor_reading_counts, uint16_t min_calib_pedal_travel_counts,
                                                uint16_t max_calib_pedal_travel_counts, float implausibility_margin)
{
    // order the calibrated values so a negative slope sensor (min > max) is handled the same as a positive slope one
    const float low_counts = static_cast<float>(std::min(min_calib_pedal_travel_counts, max_calib_pedal_travel_counts));
    const float high_counts = static_cast<float>(std::max(min_calib_pedal_travel_counts, max_calib_pedal_travel_counts));
    const float margin_counts = (high_counts - low_counts) * implausibility_margin;

    const float reading = static_cast<float>(curr_sensor_reading_counts);
    return (reading < (low_counts - margin_counts)) || (reading > (high_counts + margin_counts));
}

bool PedalsSystem::_isSensorOutOfElectricalRange(uint16_t curr_sensor_reading_counts)
{
    return (curr_sensor_reading_counts <= pedals_system_default_params::MIN_VALID_SENSOR_COUNTS) || (curr_sensor_reading_counts >= pedals_system_default_params::MAX_VALID_SENSOR_COUNTS);
}

float PedalsSystem::_removeDeadzone(float pedal_travel_percentage, float deadzone)
{
    const float usable_range = 1.0f - (2.0f * deadzone);
    const float travel_without_deadzone = (pedal_travel_percentage - deadzone) / usable_range;
    return std::min(std::max(travel_without_deadzone, 0.0f), 1.0f);
}