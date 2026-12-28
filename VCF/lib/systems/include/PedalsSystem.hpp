#ifndef PEDALS_SYSTEM_HPP
#define PEDALS_SYSTEM_HPP

/* ETL Library */
#include <etl/singleton.h>

/* External Includes */
#include "SharedFirmwareTypes.h"
#include <cmath>


/**
 * The Pedals System is safety-critical, so it is heavily restricted by the rules (FSAE Rules T.4.2 for the
 * accelerator pedal, T.4.3 for the brake).
 *
 * Accelerator: the rules require two redundant Accelerator Pedal Position Sensors (APPS).
 * Brake: the Brake System Encoder (BSE) only needs one sensor. We use a single load cell.
 *
 * Rules this system implements:
 *   1) Implausibility is a deviation of more than 10% pedal travel between the APPS.            FSAE Rules T.4.2.4
 *   2) If an implausibility lasts more than 100 ms, motor power must be cut.                    FSAE Rules T.4.2.5
 *   3) A sensor has failed when an open or short circuit puts its signal outside the normal
 *      operating range. This applies to the APPS and the BSE.                                   FSAE Rules T.4.2.10, T.4.3.4
 *   4) Motor power must be cut when the mechanical brakes are actuated and the APPS signals more
 *      than 25% pedal travel, until the APPS signals less than 5%.                              FSAE Rules EV.4.7
 */
namespace pedals_system_default_params
{
    // Rules values (fixed)
    constexpr unsigned long MAX_IMPLAUSIBILITY_DURATION_MS = 100;    // T.4.2.5
    constexpr float MAX_IMPLAUSIBILITY_PEDAL_TRAVEL_PERCENT = 0.10F; // T.4.2.4
    constexpr float APPS_BRAKE_PLAUSIBILITY_ACCEL_PERCENT = 0.25F;   // EV.4.7: power off when mech brakes are actuated AND APPS > 25%

    // Tuned values
    constexpr float CLEAR_ACCEL_IMPLAUSE_PERCENT = 0.05F;   // accel must drop to or below this to clear a latched implausibility
    constexpr float ACCEL_DEADZONE_MARGIN = 0.03F;          // deadzone on each end of accel travel
    constexpr float BRAKE_DEADZONE_MARGIN = 0.04F;          // deadzone on each end of brake travel
    constexpr float ACCEL_IMPLAUSIBILITY_MARGIN = 0.10F;    // how far (fraction of calibrated span) an APPS may read past its calibrated
                                                            // min/max travel before it is implausible. Not a rules value.
    constexpr uint16_t MIN_CALIBRATION_SPAN_COUNTS = 500;   // recalibrateMinMax() only applies a sensor's new min/max if it moved at least this
                                                            // many counts, i.e. the pedal was actually pressed through its travel.

    // A reading at or outside these limits means an open circuit / short (FSAE T.4.2.10, T.4.3.4), shared by both APPS and the brake load cell
    constexpr uint16_t MIN_VALID_SENSOR_COUNTS = 90;    // ~0.07 V. At or below: open circuit (pulled down) or short to GND
    constexpr uint16_t MAX_VALID_SENSOR_COUNTS = 4000;  // ~3.22 V. At or above: short to supply
} // namespace pedals_system_default_params

/**
 * @struct Accel pedal params.
 * @brief The accel pedal has two redundant sensors (APPS, FSAE T.4.2) that are evaluated against each other.
 */
struct AccelPedalParams_s
{
    uint16_t apps_1_min_pedal_travel_counts;    // sensor 1 value at min pedal travel (analog 0-4095)
    uint16_t apps_1_max_pedal_travel_counts;    // sensor 1 value at max pedal travel (analog 0-4095)
    uint16_t apps_2_min_pedal_travel_counts;    // sensor 2 value at min pedal travel (analog 0-4095)
    uint16_t apps_2_max_pedal_travel_counts;    // sensor 2 value at max pedal travel (analog 0-4095)

    float activation_threshold_percentage;
    float deadzone_margin; // "Deadzone" margin on each side, in percent. (i.e. if deadzone_margin = 0.05, then the range 0.05-0.95 will be scaled up to 0.0-1.0)
    float implausibility_margin; // Out-of-range implausibility margin (0.0 to 1.0). If margin is 0.10, then the pedal can travel 10% beyond the measured min/max before triggering an OOR implausibility.
};

/**
 * @struct Brake pedal params.
 * @brief The brake pedal has a single load cell.
 */
struct BrakePedalParams_s
{
    uint16_t min_brake;          // Load cell value with the pedal at rest (analog 0-4095)
    uint16_t max_brake;          // Load cell value at full braking (analog 0-4095)

    float activation_threshold_percentage;
    float deadzone_margin;       // "Deadzone" margin on each side, in percent. Same meaning as AccelPedalParams_s::deadzone_margin.
    float mechanical_activation_percentage; // Ranges from 0.0 to 1.0. The percent at which the mechanical brake engages.
    float brake_high_plausibility_percentage; // Min brake percent expected while brake high is asserted. If brake high is asserted and the load
                                              // cell reads below this, the load cell is implausible (likely failed low or unplugged).
};

struct PedalsSystemParams_s
{
    AccelPedalParams_s accel_pedal_params;
    BrakePedalParams_s brake_pedal_params;

    unsigned long max_implausibility_duration_ms;  // max time an implausibility can last before motor power is cut (FSAE T.4.2.5)
    float max_implausibility_pedal_travel_percent; // max difference in pedal travel between the APPS (FSAE T.4.2.4)
    float acceleration_percent_limit;              // accel must drop to or below this to clear a latched implausibility
};

class PedalsSystem
{
  public:
    /// @param pedal_system_params accel + brake pedal params and the system-wide values (see pedals_system_default_params)
    PedalsSystem(const PedalsSystemParams_s& pedal_system_params)
        : _pedal_system_params(pedal_system_params) {};

    uint16_t min_observed_accel_1 = 4095;
    uint16_t max_observed_accel_1 = 0;
    uint16_t min_observed_accel_2 = 4095;
    uint16_t max_observed_accel_2 = 0;
    uint16_t min_observed_brake = 4095;
    uint16_t max_observed_brake = 0;

    void setParams(const AccelPedalParams_s& accelParams, const BrakePedalParams_s& brakeParams)
    {
        _pedal_system_params.accel_pedal_params = accelParams;
        _pedal_system_params.brake_pedal_params = brakeParams;
    }

    void setPedalsSensorData(const PedalSensorData_s& pedal_data) { _sensor_data = pedal_data; }

    const PedalsSystemData_s& getPedalsSystemData() { return _system_data; }

    const PedalSensorData_s& getPedalsSensorData() { return _sensor_data; }

    float getMechBrakeActivationThreshold() { return _pedal_system_params.brake_pedal_params.mechanical_activation_percentage; }

    /// @brief Pedal evaluation function that takes in the direct analog values of the pedals and
    ///        returns all of the pedals system data.
    void evaluatePedals(PedalSensorData_s pedal_data, unsigned long curr_millis);

    AccelPedalParams_s getAccelParams() { return _pedal_system_params.accel_pedal_params; }

    BrakePedalParams_s getBrakeParams() { return _pedal_system_params.brake_pedal_params; }

    /**
     * @brief Calibration step 1 (record): tracks the lowest and highest raw reading of each sensor seen since startup.
     *        This is called constantly and it does not change the calibration. The observed values are only applied when recalibrateMinMax() runs.
     * @param curr_values the current sensor readings
     *
     * NOTE: These are the true min/max readings, NOT the "value at min/max travel" in the pedal params.
     * WARNING: The observed values are never reset, so a glitch (noise spike or unplugged sensor) becomes a permanent extreme until the next power cycle.
     */
    void updateObservedPedalLimits(const PedalSensorData_s& curr_values);

    /**
     * @brief Calibration step 2 (apply): turns the observed min/max readings from updateObservedPedalLimits() into the calibrated pedal travel values used by evaluatePedals().
     *        A sensor whose observed span is less than MIN_CALIBRATION_SPAN_COUNTS keeps its old calibration (the pedal was not pressed
     *        through its travel), so calibrating by mistake cannot leave a tiny span where noise reads as full travel.
     *        The two APPS are applied together: if either span is too small, neither changes, so they stay calibrated as a pair.
     * @param curr_values the current sensor readings, with both pedals released
     * @return true if both the accel and brake calibration were applied, false if either was skipped
     *
     * NOTE: This requires both pedals to be near 0% travel (brake load cell at rest)!
     * WARNING: This should only be called when driver holds the pedals-recalibrate button!
     */
    bool recalibrateMinMax(const PedalSensorData_s& curr_values);

  private:
    PedalsSystemParams_s _pedal_system_params{};
    PedalsSystemData_s _system_data{};
    PedalSensorData_s _sensor_data{};
    bool _implausibility_occured = false;
    bool _is_implausibility_timer_running = false;  // separate flag, so an implausibility starting at millis() == 0 still times out
    unsigned long _implausibility_start_time = 0;

    /**
     * @brief Method scales one sensor reading (APPS or brake load cell) from counts to pedal travel percentage. 0 at min pedal travel
     *        (pedal at rest), 1 at max pedal travel. Works for both positive and negative slope sensors (min > max).
     * @param curr_sensor_reading_counts the sensor reading (analog 0-4095)
     * @param min_pedal_travel_sensor_reading_counts the sensor reading at min pedal travel (rest)
     * @param max_pedal_travel_sensor_reading_counts the sensor reading at max pedal travel
     * @return pedal travel percentage, NOT clamped
     *
     * NOTE: a reading past rest (e.g. sensor drift) comes out negative, so it does not count as pressing the pedal.
     */
    float _convertRawCountsToPedalTravelPercentage(uint16_t curr_sensor_reading_counts, uint16_t min_pedal_travel_sensor_reading_counts,
                                                   uint16_t max_pedal_travel_sensor_reading_counts);

    /**
     * @brief Method to determine the final percentage of accel pedal travel.
     * @param apps_1_reading_pedal_travel APPS 1 pedal travel (0-1, before deadzone removal)
     * @param apps_2_reading_pedal_travel APPS 2 pedal travel (0-1, before deadzone removal)
     */
    float _calcOverallAccelPedalPercentage(float apps_1_reading_pedal_travel, float apps_2_reading_pedal_travel, const AccelPedalParams_s& params);

    /**
     * @brief Method combines two checks. Checks the two APPS against each other and against their calibration. The accel pedal is implausible if either:
     *        1) The sensors disagree by more than max_implausibility_pedal_travel_percent (10%) pedal travel. FSAE Rules T.4.2.4
     *        2) Either sensor reads past its calibrated min/max travel by implausibility_margin. Not a rules requirement: an extra
     *           software check that catches a sensor that slipped or lost calibration while its signal is still 'electrically' valid.
     * @param apps_1_reading_pedal_travel APPS 1 pedal travel (0-1, before deadzone removal)
     * @param apps_2_reading_pedal_travel APPS 2 pedal travel (0-1, before deadzone removal)
     * @param apps_1_reading_counts APPS 1 reading (analog 0-4095)
     * @param apps_2_reading_counts APPS 2 reading (analog 0-4095)
     * @return true if the accel pedal is implausible
     */
    bool _isAccelPedalImplausible(float apps_1_reading_pedal_travel, float apps_2_reading_pedal_travel, uint16_t apps_1_reading_counts,
                                uint16_t apps_2_reading_counts, const AccelPedalParams_s& params);

    /**
     * @brief Checks if one APPS reads too far past its calibrated travel range. The allowed range is the calibrated min-max
     *        travel widened on both ends by implausibility_margin * |max - min|.
     * @param curr_sensor_reading_counts the sensor reading (analog 0-4095)
     * @param min_calib_pedal_travel_counts the calibrated sensor reading at min pedal travel
     * @param max_calib_pedal_travel_counts the calibrated sensor reading at max pedal travel
     * @param implausibility_margin allowed overshoot on each end, as a fraction of the calibrated span
     * @return true if the reading is outside the widened range
     */
    bool _isReadingOutsideCalibratedRange(uint16_t curr_sensor_reading_counts, uint16_t min_calib_pedal_travel_counts,
                                        uint16_t max_calib_pedal_travel_counts, float implausibility_margin);


    /// @brief function to determine if the implausibility duration has been exceeded
    /// @param curr_time the current time in milliseconds
    bool _isMaxDurationOfImplausibilityExceeded(unsigned long curr_time);

    /**
     * @brief Checks if a sensor has failed open or shorted, by checking that its reading is outside the sensor's normal electrical
     *        output range. FSAE Rules T.4.2.10 (APPS), T.4.3.4 (BSE)
     * @param curr_sensor_reading_counts the sensor reading (analog 0-4095)
     * @return true if the reading is at or below MIN_VALID_SENSOR_COUNTS (open or short to GND) or at or above MAX_VALID_SENSOR_COUNTS (short to supply)
     */
    bool _isSensorOutOfElectricalRange(uint16_t curr_sensor_reading_counts);

    /**
     * @brief Method removes the deadzone from the final/overall pedal travel percentage.
     *        The bottom and top deadzone of travel are cut off and the remaining range is stretched back to 0-1.
     * @param pedal_travel_percentage pedal travel percentage without deadzone removed
     * @param deadzone deadzone on each end of travel
     * @return pedal travel percentage with the deadzone removed, clamped to 0-1
     */
    float _removeDeadzone(float pedal_travel_percentage, float deadzone);
};

using PedalsSystemInstance = etl::singleton<PedalsSystem>;

#endif /* PEDALS_SYSTEM_HPP */
