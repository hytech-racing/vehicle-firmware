#ifndef DRIVERLESSSYSTEM_H
#define DRIVERLESSSYSTEM_H

#include "RDC_Constants.hpp"

#include <SharedFirmwareTypes.h>
#include <etl/delegate.h>
#include <etl/singleton.h>

enum class SolenoidStartupPhase_e
{
    NOT_STARTED,
    BOTH_ON_BEFORE_CHECK_1,
    CHECK_1,
    BOTH_ON_BETWEEN_CHECKS,
    CHECK_2,
    COMPLETE,
    FAILED
};

enum class SolenoidCheckResult_e
{
    NOT_STARTED,
    RUNNING,
    PASS,
    FAIL
};

struct SolenoidCheckResult_s
{
    SolenoidCheckResult_e result = SolenoidCheckResult_e::NOT_STARTED;
    unsigned long started_ms = 0;
    unsigned long ended_ms = 0;
};

#if RDC_DEBUG_PRINT
struct BrakePressureCheckDiagnostics_s
{
    BrakeFluidPressureData_s pressures{};
    bool passed_threshold = false;
    bool evaluated = false;
};

struct DriverlessStartupDiagnostics_s
{
    bool watchdog_seen_ok;
    unsigned long watchdog_start_ms;
    bool no_ts_passed;
    SolenoidStartupPhase_e phase;
    SolenoidCheckResult_s check_1;
    SolenoidCheckResult_s check_2;
    BrakePressureCheckDiagnostics_s solenoid_1_pressure_check;
    BrakePressureCheckDiagnostics_s solenoid_2_pressure_check;
};
#endif

class DriverlessSystem
{
  public:
    DriverlessSystem(
        etl::delegate<void(bool, SolenoidState_s)> commandFDCDelegate,
        etl::delegate<DriverlessMission_e()> getDriverlessMissionDelegate,
        etl::delegate<EBSData_s()> getEbsDataDelegate,
        etl::delegate<bool()> getWatchdogStatusDelegate,
        etl::delegate<unsigned long()> getCurrentMillisDelegate,
        etl::delegate<BrakeFluidPressureData_s()> getCurrentBrakeDataDelegate)
        : _commandFDCDelegate(commandFDCDelegate),
          _getDriverlessMissionDelegate(getDriverlessMissionDelegate),
          _getEbsDataDelegate(getEbsDataDelegate),
          _getWatchdogStatusDelegate(getWatchdogStatusDelegate),
          _getCurrentMillisDelegate(getCurrentMillisDelegate),
          _getCurrentBrakeDataDelegate(getCurrentBrakeDataDelegate)
    {
    }

    bool startupCheckNoTS();
    bool startupCheckTSActive();
    void cancelSolenoidChecks();

    void resetNoTSValues();
    void resetTSActiveValues();
    bool ebs_ok();

#if RDC_DEBUG_PRINT
    DriverlessStartupDiagnostics_s getStartupDiagnostics() const
    {
        return {
            _watchdog_been_ok,
            _startup_check_start_time_millis,
            _no_ts_startup_ok,
            _solenoid_startup_phase,
            _check_1,
            _check_2,
            _solenoid_1_pressure_check,
            _solenoid_2_pressure_check};
    }
#endif

  private:
    void _startSolenoidPhase(SolenoidStartupPhase_e phase, unsigned long now);
    void _finishSolenoidCheck(SolenoidCheckResult_e result, unsigned long now);
    SolenoidState_s _requestedSolenoids() const;

    etl::delegate<void(bool, SolenoidState_s)> _commandFDCDelegate; // continue toggle watchdog, solenoid control
    etl::delegate<DriverlessMission_e()> _getDriverlessMissionDelegate;
    etl::delegate<EBSData_s()> _getEbsDataDelegate;
    etl::delegate<bool()> _getWatchdogStatusDelegate;
    etl::delegate<unsigned long()> _getCurrentMillisDelegate;
    etl::delegate<BrakeFluidPressureData_s()> _getCurrentBrakeDataDelegate;

    bool _watchdog_been_ok = false;
    unsigned long _startup_check_start_time_millis = 0;

    bool _no_ts_startup_ok = false;

    SolenoidStartupPhase_e _solenoid_startup_phase = SolenoidStartupPhase_e::NOT_STARTED;
    unsigned long _phase_started_ms = 0;
    unsigned long _matching_since_ms = 0;
    bool _feedback_matches = false;
    SolenoidCheckResult_s _check_1;
    SolenoidCheckResult_s _check_2;
#if RDC_DEBUG_PRINT
    BrakePressureCheckDiagnostics_s _solenoid_1_pressure_check;
    BrakePressureCheckDiagnostics_s _solenoid_2_pressure_check;
#endif
};

using DriverlessSystemInstance = etl::singleton<DriverlessSystem>;

#endif // DRIVERLESSSYSTEM_H
