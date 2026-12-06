#include "DriverlessSystem.hpp"

#include "RDC_Constants.hpp"
#include "SharedFirmwareTypes.h"

bool DriverlessSystem::startupCheckNoTS()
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
    //     _startup_check_start_time_millis = _getCurrentMillisDelegate();
    //     _commandFDCDelegate(false, 0);
    //     return false;
    // }

    // if (_watchdog_been_ok && (_getCurrentMillisDelegate() - _startup_check_start_time_millis > RDCConstants::STARTUP_WATCHDOG_CHECK_DELAY_MS))
    // {
        _commandFDCDelegate(true, 0);
        _no_ts_startup_ok = true;
        return true;
    // }
    // else
    // {
    //     return false;
    // }
}

bool DriverlessSystem::startupCheckTSActive()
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

    const unsigned long now = _getCurrentMillisDelegate();
    if (_solenoid_startup_phase == Phase::NOT_STARTED)
    {
        _startSolenoidPhase(Phase::BOTH_ON_BEFORE_CHECK_1, now);
    }

    const EBSData_s ebs = _getEbsDataDelegate();
    const unsigned long ebs_age_ms = now - ebs.pressure_last_recv_millis;
    const bool ebs_ok = ebs.received && ebs_age_ms <= RDCConstants::SOLENOID_FEEDBACK_TIMEOUT_MS //&& _getWatchdogStatusDelegate()
                        && ebs.pressure_1 > RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI
                        && ebs.pressure_2 > RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI;
    const unsigned long phase_elapsed_ms = now - _phase_started_ms;
    if (phase_elapsed_ms >= RDCConstants::SINGLE_SOLENOID_VALIDATION_DELAY_MS
        || (!ebs_ok && _solenoid_startup_phase != Phase::BOTH_ON_BEFORE_CHECK_1))
    {
        cancelSolenoidChecks();
        return false;
    }

    const uint8_t requested_mask = _requestedSolenoidMask();
    _commandFDCDelegate(true, ebs_ok ? requested_mask : RDCConstants::SOLENOIDS_OFF);
    const bool checking = _solenoid_startup_phase == Phase::CHECK_1 || _solenoid_startup_phase == Phase::CHECK_2;
    unsigned long brake_age_ms = 0;
    bool brakes_ok = true;
    if (checking)
    {
        const BrakeFluidPressureData_s brake_data = _getCurrentBrakeDataDelegate();
        brake_age_ms = now - brake_data.last_recv_millis;
        const bool brakes_pressurized = brake_data.brake_fluid_pressure_data_front > RDCConstants::BRAKE_FLUID_PRESSURE_THRESHOLD_PSI
                                        && brake_data.brake_fluid_pressure_data_rear > RDCConstants::BRAKE_FLUID_PRESSURE_THRESHOLD_PSI;
        brakes_ok = brake_data.received && brake_age_ms <= RDCConstants::SOLENOID_FEEDBACK_TIMEOUT_MS
                    && brake_age_ms < phase_elapsed_ms && brakes_pressurized;
#if RDC_DEBUG_PRINT
        auto& pressure_check = _solenoid_startup_phase == Phase::CHECK_1 ? _solenoid_1_pressure_check : _solenoid_2_pressure_check;
        pressure_check = {brake_data, brakes_pressurized, brake_data.received};
#endif
    }

    if (!ebs_ok || ebs_age_ms >= phase_elapsed_ms || ebs.solenoid_mask != requested_mask || !brakes_ok)
    {
        _feedback_matches = false;
        return false;
    }

    // A new FDC transition restarts the dwell, even if both reports were received between state-machine ticks.
    if (!_feedback_matches || now - ebs.solenoid_state_since_millis < now - _matching_since_ms)
    {
        _matching_since_ms = now;
        _feedback_matches = true;
    }

    const unsigned long dwell_ms = checking ? RDCConstants::SOLENOID_MIN_WAIT_MS : RDCConstants::SOLENOID_SETTLE_MS;
    const unsigned long matching_ms = now - _matching_since_ms;

    // A cached sample cannot satisfy the timer. Require new feedback at or after the end of the dwell.
    if (matching_ms < dwell_ms + ebs_age_ms || (checking && matching_ms < dwell_ms + brake_age_ms))
    {
        return false;
    }

    switch (_solenoid_startup_phase)
    {
    case Phase::BOTH_ON_BEFORE_CHECK_1:
        _startSolenoidPhase(Phase::CHECK_1, now);
        break;
    case Phase::CHECK_1:
        _finishSolenoidCheck(Result::PASS, now);
        _startSolenoidPhase(Phase::BOTH_ON_BETWEEN_CHECKS, now);
        break;
    case Phase::BOTH_ON_BETWEEN_CHECKS:
        _startSolenoidPhase(Phase::CHECK_2, now);
        break;
    case Phase::CHECK_2:
        _finishSolenoidCheck(Result::PASS, now);
        _startSolenoidPhase(Phase::COMPLETE, now);
        break;
    default:
        return false;
    }

    _commandFDCDelegate(true, _requestedSolenoidMask());
    return _solenoid_startup_phase == Phase::COMPLETE;
}

void DriverlessSystem::cancelSolenoidChecks()
{
    using Phase = SolenoidStartupPhase_e;
    if (_solenoid_startup_phase != Phase::NOT_STARTED && _solenoid_startup_phase != Phase::COMPLETE
        && _solenoid_startup_phase != Phase::FAILED)
    {
        const unsigned long now = _getCurrentMillisDelegate();
        _finishSolenoidCheck(SolenoidCheckResult_e::FAIL, now);
        _startSolenoidPhase(Phase::FAILED, now);
    }
    _commandFDCDelegate(false, RDCConstants::SOLENOIDS_OFF);
}

void DriverlessSystem::_startSolenoidPhase(SolenoidStartupPhase_e phase, unsigned long now)
{
    _solenoid_startup_phase = phase;
    _phase_started_ms = now;
    _feedback_matches = false;

    if (phase == SolenoidStartupPhase_e::CHECK_1)
    {
        _check_1 = {SolenoidCheckResult_e::RUNNING, now, 0};
    }
    else if (phase == SolenoidStartupPhase_e::CHECK_2)
    {
        _check_2 = {SolenoidCheckResult_e::RUNNING, now, 0};
    }
}

void DriverlessSystem::_finishSolenoidCheck(SolenoidCheckResult_e result, unsigned long now)
{
    if (_solenoid_startup_phase == SolenoidStartupPhase_e::CHECK_1)
    {
        _check_1.result = result;
        _check_1.ended_ms = now;
    }
    else if (_solenoid_startup_phase == SolenoidStartupPhase_e::CHECK_2)
    {
        _check_2.result = result;
        _check_2.ended_ms = now;
    }
}

uint8_t DriverlessSystem::_requestedSolenoidMask() const
{
    switch (_solenoid_startup_phase)
    {
    case SolenoidStartupPhase_e::CHECK_1:
        return RDCConstants::SOLENOID_1_ON;
    case SolenoidStartupPhase_e::CHECK_2:
        return RDCConstants::SOLENOID_2_ON;
    case SolenoidStartupPhase_e::BOTH_ON_BEFORE_CHECK_1:
    case SolenoidStartupPhase_e::BOTH_ON_BETWEEN_CHECKS:
    case SolenoidStartupPhase_e::COMPLETE:
        return RDCConstants::SOLENOIDS_BOTH_ON;
    default:
        return RDCConstants::SOLENOIDS_OFF;
    }
}

void DriverlessSystem::resetNoTSValues()
{
    _watchdog_been_ok = false;
    _startup_check_start_time_millis = 0;
    _no_ts_startup_ok = false;
}

bool DriverlessSystem::ebs_ok()
{
    bool ebs_ok = _getEbsDataDelegate().received && _getEbsDataDelegate().pressure_1 > RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI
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
#if RDC_DEBUG_PRINT
    _solenoid_1_pressure_check = {};
    _solenoid_2_pressure_check = {};
#endif
}
