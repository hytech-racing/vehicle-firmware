#include "DriverlessSystem.hpp"

#include "RDC_Constants.hpp"
#include "SharedFirmwareTypes.h"

bool DriverlessSystem::startupCheckNoTS([[maybe_unused]] unsigned long curr_millis)
{
    // 1. check dv mission is selected
    // 2. EBS air pressure > thereshold
    // 3. Stop toggling watchdog -> ebs supervisor must fail
    EBSData_s ebs_data = _getEbsDataDelegate();

    if (_getDriverlessMissionDelegate() == DriverlessMission_e::OFF)
    {
        return false;
    }

    if (ebs_data.pressure_1 < RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI || ebs_data.pressure_2 < RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI)
    {
        return false;
    }

    // if (_getWatchdogStatusDelegate())
    // {
    //     _watchdog_been_ok = true;
    //     _startup_check_start_time_millis = curr_millis;
    //     _commandFDCDelegate(false, SolenoidState_s{});
    //     return false;
    // }

    // if (_watchdog_been_ok && (curr_millis - _startup_check_start_time_millis > RDCConstants::STARTUP_WATCHDOG_CHECK_DELAY_MS))
    // {
    _commandFDCDelegate(true, SolenoidState_s{});
    _no_ts_startup_ok = true;
    return true;
    // }
    // else
    // {
    //     return false;
    // }
}

bool DriverlessSystem::startupCheckTSActive(unsigned long curr_millis)
{
    using Phase = SolenoidStartupPhase_e;
    using Result = SolenoidCheckResult_e;

    if (_solenoid_startup_phase == Phase::COMPLETE)
    {
        return true;
    }
    if (_solenoid_startup_phase == Phase::FAILED)
    {
        return false;
    }

    if (_solenoid_startup_phase == Phase::NOT_STARTED)
    {
        _startSolenoidPhase(Phase::BOTH_ON_BEFORE_CHECK_1, curr_millis);
    }

    const EBSData_s ebs = _getEbsDataDelegate();
    const unsigned long ebs_age_ms = curr_millis - ebs.pressure_last_recv_millis;
    const bool ebs_ok = ebs.received
                        && ebs_age_ms <= RDCConstants::EBS_FEEDBACK_TIMEOUT_MS //&& _getWatchdogStatusDelegate()
                        && ebs.pressure_1 > RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI
                        && ebs.pressure_2 > RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI;
    const unsigned long phase_elapsed_ms = curr_millis - _phase_started_ms;
    if (phase_elapsed_ms >= RDCConstants::SOLENOID_VALIDATION_TIMEOUT_MS || (!ebs_ok && _solenoid_startup_phase != Phase::BOTH_ON_BEFORE_CHECK_1))
    {
        cancelSolenoidChecks(curr_millis);
        return false;
    }

    const SolenoidState_s requested_solenoids = _requestedSolenoids();
    _commandFDCDelegate(true, ebs_ok ? requested_solenoids : SolenoidState_s{});
    const bool checking = _solenoid_startup_phase == Phase::CHECK_1 || _solenoid_startup_phase == Phase::CHECK_2;
    unsigned long brake_age_ms = 0;
    bool brakes_ok = true;
    if (checking)
    {
        const BrakeFluidPressureData_s brake_data = _getCurrentBrakeDataDelegate();
        brake_age_ms = curr_millis - brake_data.last_recv_millis;
        const bool brakes_pressurized = brake_data.brake_fluid_pressure_data_front > RDCConstants::BRAKE_FLUID_PRESSURE_THRESHOLD_PSI
                                        && brake_data.brake_fluid_pressure_data_rear > RDCConstants::BRAKE_FLUID_PRESSURE_THRESHOLD_PSI;
        brakes_ok = brake_data.received && brake_age_ms <= RDCConstants::EBS_FEEDBACK_TIMEOUT_MS && brake_age_ms < phase_elapsed_ms && brakes_pressurized;
        auto& pressure_check = _solenoid_startup_phase == Phase::CHECK_1 ? _solenoid_1_pressure_check : _solenoid_2_pressure_check;
        pressure_check = {brake_data, brakes_pressurized, brake_data.received};
    }

    const bool solenoids_match =
        requested_solenoids.solenoid_1_on == ebs.reported_solenoids.solenoid_1_on && requested_solenoids.solenoid_2_on == ebs.reported_solenoids.solenoid_2_on;

    if (!ebs_ok || ebs_age_ms >= phase_elapsed_ms || !solenoids_match || !brakes_ok)
    {
        _feedback_matches = false;
        return false;
    }

    // A new FDC transition restarts the dwell, even if both reports were received between state-machine ticks.
    if (!_feedback_matches || curr_millis - ebs.solenoid_state_since_millis < curr_millis - _matching_since_ms)
    {
        _matching_since_ms = curr_millis;
        _feedback_matches = true;
    }

    const unsigned long dwell_ms = checking ? RDCConstants::BRAKE_CHECK_HOLD_MS : RDCConstants::BOTH_SOLENOIDS_ON_HOLD_MS;
    const unsigned long matching_ms = curr_millis - _matching_since_ms;

    // A cached sample cannot satisfy the timer. Require new feedback at or after the end of the dwell.
    if (matching_ms < dwell_ms + ebs_age_ms || (checking && matching_ms < dwell_ms + brake_age_ms))
    {
        return false;
    }

    switch (_solenoid_startup_phase)
    {
    case Phase::BOTH_ON_BEFORE_CHECK_1:
        _startSolenoidPhase(Phase::CHECK_1, curr_millis);
        break;
    case Phase::CHECK_1:
        _finishSolenoidCheck(Result::PASS, curr_millis);
        _startSolenoidPhase(Phase::BOTH_ON_BETWEEN_CHECKS, curr_millis);
        break;
    case Phase::BOTH_ON_BETWEEN_CHECKS:
        _startSolenoidPhase(Phase::CHECK_2, curr_millis);
        break;
    case Phase::CHECK_2:
        _finishSolenoidCheck(Result::PASS, curr_millis);
        _startSolenoidPhase(Phase::COMPLETE, curr_millis);
        break;
    default:
        return false;
    }

    _commandFDCDelegate(true, _requestedSolenoids());
    return _solenoid_startup_phase == Phase::COMPLETE;
}

void DriverlessSystem::cancelSolenoidChecks(unsigned long curr_millis)
{
    using Phase = SolenoidStartupPhase_e;
    if (_solenoid_startup_phase != Phase::NOT_STARTED && _solenoid_startup_phase != Phase::COMPLETE && _solenoid_startup_phase != Phase::FAILED)
    {
        _finishSolenoidCheck(SolenoidCheckResult_e::FAIL, curr_millis);
        _startSolenoidPhase(Phase::FAILED, curr_millis);
    }
    _commandFDCDelegate(false, SolenoidState_s{});
}

void DriverlessSystem::_startSolenoidPhase(SolenoidStartupPhase_e phase, unsigned long curr_millis)
{
    _solenoid_startup_phase = phase;
    _phase_started_ms = curr_millis;
    _feedback_matches = false;

    if (phase == SolenoidStartupPhase_e::CHECK_1)
    {
        _check_1 = {SolenoidCheckResult_e::RUNNING, curr_millis, 0};
    }
    else if (phase == SolenoidStartupPhase_e::CHECK_2)
    {
        _check_2 = {SolenoidCheckResult_e::RUNNING, curr_millis, 0};
    }
}

void DriverlessSystem::_finishSolenoidCheck(SolenoidCheckResult_e result, unsigned long curr_millis)
{
    if (_solenoid_startup_phase == SolenoidStartupPhase_e::CHECK_1)
    {
        _check_1.result = result;
        _check_1.ended_ms = curr_millis;
    }
    else if (_solenoid_startup_phase == SolenoidStartupPhase_e::CHECK_2)
    {
        _check_2.result = result;
        _check_2.ended_ms = curr_millis;
    }
}

SolenoidState_s DriverlessSystem::_requestedSolenoids() const
{
    SolenoidState_s requested{}; // Both Solenoids Start Unpowered, meaning that EBS is Active.

    switch (_solenoid_startup_phase)
    {
    case SolenoidStartupPhase_e::CHECK_1:
        requested.solenoid_1_on = true;
        requested.solenoid_2_on = false;
        break;

    case SolenoidStartupPhase_e::CHECK_2:
        requested.solenoid_1_on = false;
        requested.solenoid_2_on = true;
        break;

    case SolenoidStartupPhase_e::BOTH_ON_BEFORE_CHECK_1:
    case SolenoidStartupPhase_e::BOTH_ON_BETWEEN_CHECKS:
    case SolenoidStartupPhase_e::COMPLETE:
        requested.solenoid_1_on = true;
        requested.solenoid_2_on = true;
        break;

    default:
        break; // Both Solenoids Remain Unpowered, meaning that EBS Is Active.
    }

    return requested;
}

void DriverlessSystem::resetNoTSValues()
{
    _watchdog_been_ok = false;
    _startup_check_start_time_millis = 0;
    _no_ts_startup_ok = false;
}

bool DriverlessSystem::ebs_ok()
{
    bool ebs_ok = _getEbsDataDelegate().received
                  && _getEbsDataDelegate().pressure_1 > RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI
                  && _getEbsDataDelegate().pressure_2 > RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI;
    return ebs_ok;
}

void DriverlessSystem::resetTSActiveValues()
{
    _solenoid_startup_phase = SolenoidStartupPhase_e::NOT_STARTED;
    _phase_started_ms = 0;
    _matching_since_ms = 0;
    _feedback_matches = false;
    _check_1 = {};
    _check_2 = {};
    _solenoid_1_pressure_check = {};
    _solenoid_2_pressure_check = {};
}
