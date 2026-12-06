#include "DriverlessStateMachine.hpp"
#include "DriverlessSystem.hpp"
#include "RDC_Constants.hpp"

#include <gtest/gtest.h>
#include <stddef.h>
#include <vector>

struct FdcCommand
{
    bool toggle;
    uint8_t solenoid;
};

DriverlessMission_e mission = DriverlessMission_e::OFF;
EBSData_s ebs_data = {};
bool supervisor_ok = false;
unsigned long current_millis = 0;
BrakeFluidPressureData_s brake_data = {};
std::vector<FdcCommand> fdc_commands;

bool eval_dsms_on = false;
VehicleState_e eval_vehicle_state = VehicleState_e::TRACTIVE_SYSTEM_NOT_ACTIVE;

void reset_driverless_inputs()
{
    mission = DriverlessMission_e::ACCELERATION;
    ebs_data = {};
    ebs_data.pressure_1 = RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI + 1;
    ebs_data.pressure_2 = RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI + 1;
    supervisor_ok = false;
    current_millis = 0;
    brake_data = {};
    fdc_commands.clear();
    eval_dsms_on = false;
    eval_vehicle_state = VehicleState_e::TRACTIVE_SYSTEM_NOT_ACTIVE;
}

void record_fdc_command(bool toggle, uint8_t solenoid)
{
    fdc_commands.push_back(FdcCommand{toggle, solenoid});
}

#define ASSERT_FDC(index, expected_toggle, expected_solenoid)                                                                                                  \
    do                                                                                                                                                         \
    {                                                                                                                                                          \
        ASSERT_LT(static_cast<size_t>(index), fdc_commands.size());                                                                                            \
        ASSERT_EQ(fdc_commands[static_cast<size_t>(index)].toggle, (expected_toggle));                                                                         \
        ASSERT_EQ(fdc_commands[static_cast<size_t>(index)].solenoid, static_cast<uint8_t>(expected_solenoid));                                                 \
    } while (0)

etl::delegate<void(bool, uint8_t)> mock_command_fdc = etl::delegate<void(bool, uint8_t)>::create<record_fdc_command>();

etl::delegate<DriverlessMission_e()> mock_mission = etl::delegate<DriverlessMission_e()>::create([]() -> DriverlessMission_e { return mission; });

etl::delegate<EBSData_s()> mock_ebs_data = etl::delegate<EBSData_s()>::create([]() -> EBSData_s { return ebs_data; });

etl::delegate<bool()> mock_supervisor_ok = etl::delegate<bool()>::create([]() -> bool { return supervisor_ok; });

etl::delegate<unsigned long()> mock_millis = etl::delegate<unsigned long()>::create([]() -> unsigned long { return current_millis; });

etl::delegate<BrakeFluidPressureData_s()> mock_brake_data =
    etl::delegate<BrakeFluidPressureData_s()>::create([]() -> BrakeFluidPressureData_s { return brake_data; });

etl::delegate<bool()> mock_eval_dsms_on = etl::delegate<bool()>::create([]() -> bool { return eval_dsms_on; });

etl::delegate<VehicleState_e()> mock_eval_vehicle_state = etl::delegate<VehicleState_e()>::create([]() -> VehicleState_e { return eval_vehicle_state; });

etl::delegate<bool()> mock_eval_ebs_pressure_ok = etl::delegate<bool()>::create(
    []() -> bool
    { return ebs_data.pressure_1 > RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI && ebs_data.pressure_2 > RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI; });

DriverlessSystem make_driverless_system()
{
    return DriverlessSystem(mock_command_fdc, mock_mission, mock_ebs_data, mock_supervisor_ok, mock_millis, mock_brake_data);
}

void set_brake_pressure(uint16_t front, uint16_t rear)
{
    brake_data.brake_fluid_pressure_data_front = front;
    brake_data.brake_fluid_pressure_data_rear = rear;
}

TEST(DriverlessSystem, StartupNoTsRejectsUnselectedMissionAndLowAirPressure)
{
    reset_driverless_inputs();
    DriverlessSystem system = make_driverless_system();

    mission = DriverlessMission_e::OFF;
    supervisor_ok = true;
    current_millis = 1000;
    ASSERT_FALSE(system.startupCheckNoTS());
    ASSERT_TRUE(fdc_commands.empty());

    mission = DriverlessMission_e::ACCELERATION;
    ebs_data.pressure_1 = RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI - 1;
    ASSERT_FALSE(system.startupCheckNoTS());
    ASSERT_TRUE(fdc_commands.empty());

    ebs_data.pressure_1 = RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI + 1;
    ebs_data.pressure_2 = RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI - 1;
    ASSERT_FALSE(system.startupCheckNoTS());
    ASSERT_TRUE(fdc_commands.empty());

    // Pressure equal to the threshold passes the air-pressure gate and reaches the watchdog check.
    ebs_data.pressure_1 = RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI;
    ebs_data.pressure_2 = RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI;
    ASSERT_FALSE(system.startupCheckNoTS());
    ASSERT_EQ(fdc_commands.size(), 1u);
    ASSERT_FDC(0, false, 0);
}

TEST(DriverlessSystem, StartupNoTsRequiresSupervisorToDropAfterDelay)
{
    reset_driverless_inputs();
    DriverlessSystem system = make_driverless_system();

    current_millis = 50000;
    supervisor_ok = false;
    ASSERT_FALSE(system.startupCheckNoTS());
    ASSERT_TRUE(fdc_commands.empty());

    supervisor_ok = true;
    current_millis = 1000;
    ASSERT_FALSE(system.startupCheckNoTS());
    ASSERT_FDC(0, false, 0);

    // While the supervisor is still ok the timer restarts, and the check keeps the watchdog stopped.
    current_millis = 1000 + RDCConstants::STARTUP_WATCHDOG_CHECK_DELAY_MS;
    ASSERT_FALSE(system.startupCheckNoTS());
    ASSERT_EQ(fdc_commands.size(), 2u);
    ASSERT_FDC(1, false, 0);

    supervisor_ok = false;
    const unsigned long supervisor_dropped_at = current_millis;
    current_millis = supervisor_dropped_at + RDCConstants::STARTUP_WATCHDOG_CHECK_DELAY_MS;
    ASSERT_FALSE(system.startupCheckNoTS());
    ASSERT_EQ(fdc_commands.size(), 2u);

    current_millis = supervisor_dropped_at + RDCConstants::STARTUP_WATCHDOG_CHECK_DELAY_MS + 1;
    ASSERT_TRUE(system.startupCheckNoTS());
    ASSERT_EQ(fdc_commands.size(), 3u);
    ASSERT_FDC(2, true, 0);

    // A later sample that still shows the supervisor failed stays passed and commands the watchdog back on.
    current_millis += 10;
    ASSERT_TRUE(system.startupCheckNoTS());
    ASSERT_FDC(3, true, 0);
}

TEST(DriverlessSystem, AirPressureWellAboveTheExpectedLevelStillPasses)
{
    reset_driverless_inputs();
    DriverlessSystem system = make_driverless_system();

    // The rules set no maximum air pressure. The check is "at least the expected level".
    ebs_data.pressure_1 = 500;
    ebs_data.pressure_2 = 800;
    supervisor_ok = true;
    current_millis = 1000;
    ASSERT_FALSE(system.startupCheckNoTS());

    supervisor_ok = false;
    current_millis = 1000 + RDCConstants::STARTUP_WATCHDOG_CHECK_DELAY_MS + 1;
    ASSERT_TRUE(system.startupCheckNoTS());
}

TEST(DriverlessSystem, ResetNoTsValuesRestartsWatchdogCheck)
{
    reset_driverless_inputs();
    DriverlessSystem system = make_driverless_system();

    supervisor_ok = true;
    current_millis = 1000;
    ASSERT_FALSE(system.startupCheckNoTS());

    supervisor_ok = false;
    current_millis = 1000 + RDCConstants::STARTUP_WATCHDOG_CHECK_DELAY_MS + 1;
    ASSERT_TRUE(system.startupCheckNoTS());

    system.resetNoTSValues();
    fdc_commands.clear();
    current_millis += RDCConstants::STARTUP_WATCHDOG_CHECK_DELAY_MS + 1;
    ASSERT_FALSE(system.startupCheckNoTS());
    ASSERT_TRUE(fdc_commands.empty());

    supervisor_ok = true;
    ASSERT_FALSE(system.startupCheckNoTS());
    ASSERT_FDC(0, false, 0);

    supervisor_ok = false;
    current_millis += RDCConstants::STARTUP_WATCHDOG_CHECK_DELAY_MS;
    ASSERT_FALSE(system.startupCheckNoTS());
    current_millis += 1;
    ASSERT_TRUE(system.startupCheckNoTS());
    ASSERT_FDC(1, true, 0);
}

void update_solenoid_feedback(uint8_t mask, uint16_t front, uint16_t rear, unsigned long advance_ms)
{
    current_millis += advance_ms;
    if (!ebs_data.received || ebs_data.solenoid_mask != mask)
    {
        ebs_data.solenoid_state_since_millis = current_millis;
    }
    ebs_data.received = true;
    ebs_data.solenoid_mask = mask;
    ebs_data.pressure_last_recv_millis = current_millis;
    ebs_data.supervisor_ok = supervisor_ok = true;
    set_brake_pressure(front, rear);
    brake_data.received = true;
    brake_data.last_recv_millis = current_millis;
}

template <typename Tick>
void hold_command_feedback(Tick tick, uint8_t mask, uint16_t pressure, unsigned long dwell_ms)
{
    constexpr unsigned long sample_period_ms = 50;
    update_solenoid_feedback(mask, pressure, pressure, 1);
    tick();
    for (unsigned long elapsed_ms = 0; elapsed_ms < dwell_ms; elapsed_ms += sample_period_ms)
    {
        const unsigned long remaining_ms = dwell_ms - elapsed_ms;
        const unsigned long advance_ms = remaining_ms < sample_period_ms ? remaining_ms : sample_period_ms;
        update_solenoid_feedback(mask, pressure, pressure, advance_ms);
        tick();
    }
}

TEST(DriverlessSystem, StartupChecksEachSolenoidWithFeedbackAndEndsBothOn)
{
    using namespace RDCConstants;
    reset_driverless_inputs();
    DriverlessSystem system = make_driverless_system();
    current_millis = 20000;
    constexpr uint16_t above = BRAKE_FLUID_PRESSURE_THRESHOLD_PSI + 1;

    update_solenoid_feedback(SOLENOIDS_BOTH_ON, above, above, 0);
    ASSERT_FALSE(system.startupCheckTSActive());
    ASSERT_FDC(0, true, SOLENOIDS_BOTH_ON);

    hold_command_feedback([&]() { EXPECT_FALSE(system.startupCheckTSActive()); }, SOLENOIDS_BOTH_ON, above, SOLENOID_SETTLE_MS);
    ASSERT_FDC(fdc_commands.size() - 1, true, SOLENOID_1_ON);

    // Fresh brake pressure without the required valve combination cannot pass check 1.
    hold_command_feedback([&]() { EXPECT_FALSE(system.startupCheckTSActive()); }, SOLENOIDS_BOTH_ON, above, SOLENOID_MIN_WAIT_MS);
    ASSERT_FDC(fdc_commands.size() - 1, true, SOLENOID_1_ON);

    hold_command_feedback([&]() { EXPECT_FALSE(system.startupCheckTSActive()); }, SOLENOID_1_ON, above, SOLENOID_MIN_WAIT_MS);
    ASSERT_FDC(fdc_commands.size() - 1, true, SOLENOIDS_BOTH_ON);

    // The old combination cannot satisfy the settling phase.
    hold_command_feedback([&]() { EXPECT_FALSE(system.startupCheckTSActive()); }, SOLENOID_1_ON, above, SOLENOID_SETTLE_MS);
    ASSERT_FDC(fdc_commands.size() - 1, true, SOLENOIDS_BOTH_ON);

    hold_command_feedback([&]() { EXPECT_FALSE(system.startupCheckTSActive()); }, SOLENOIDS_BOTH_ON, above, SOLENOID_SETTLE_MS);
    ASSERT_FDC(fdc_commands.size() - 1, true, SOLENOID_2_ON);

    bool done = false;
    hold_command_feedback([&]() { done = system.startupCheckTSActive(); }, SOLENOID_2_ON, above, SOLENOID_MIN_WAIT_MS - 1);
    ASSERT_FALSE(done);
    update_solenoid_feedback(SOLENOID_2_ON, above, above, 1);
    ASSERT_TRUE(system.startupCheckTSActive());
    ASSERT_FDC(fdc_commands.size() - 1, true, SOLENOIDS_BOTH_ON);

#if RDC_DEBUG_PRINT
    const auto status = system.getStartupDiagnostics();
    ASSERT_EQ(status.phase, SolenoidStartupPhase_e::COMPLETE);
    ASSERT_EQ(status.check_1.result, SolenoidCheckResult_e::PASS);
    ASSERT_EQ(status.check_2.result, SolenoidCheckResult_e::PASS);
    ASSERT_GE(status.check_2.started_ms - status.check_1.ended_ms, SOLENOID_SETTLE_MS);
#endif

    const auto commands_at_completion = fdc_commands.size();
    ASSERT_TRUE(system.startupCheckTSActive());
    ASSERT_EQ(fdc_commands.size(), commands_at_completion);
    ASSERT_FDC(fdc_commands.size() - 1, true, SOLENOIDS_BOTH_ON);
}

TEST(DriverlessSystem, IncorrectFeedbackTimesOutAndFailureStaysLatched)
{
    using namespace RDCConstants;
    reset_driverless_inputs();
    DriverlessSystem system = make_driverless_system();
    update_solenoid_feedback(SOLENOIDS_BOTH_ON, 0, 0, 1);
    ASSERT_FALSE(system.startupCheckTSActive());
    hold_command_feedback([&]() { EXPECT_FALSE(system.startupCheckTSActive()); }, SOLENOIDS_BOTH_ON, 0, SOLENOID_SETTLE_MS);
    ASSERT_FDC(fdc_commands.size() - 1, true, SOLENOID_1_ON);
    const unsigned long started_at = current_millis;

    while (current_millis - started_at < SINGLE_SOLENOID_VALIDATION_DELAY_MS)
    {
        update_solenoid_feedback(SOLENOIDS_BOTH_ON, 500, 500, 50);
        ASSERT_FALSE(system.startupCheckTSActive());
    }
    ASSERT_FDC(fdc_commands.size() - 1, false, SOLENOIDS_OFF);

    update_solenoid_feedback(SOLENOID_1_ON, 500, 500, 1);
    ASSERT_FALSE(system.startupCheckTSActive());
    ASSERT_FDC(fdc_commands.size() - 1, false, SOLENOIDS_OFF);
#if RDC_DEBUG_PRINT
    const auto status = system.getStartupDiagnostics();
    ASSERT_EQ(status.check_1.result, SolenoidCheckResult_e::FAIL);
    ASSERT_EQ(status.check_1.started_ms, started_at);
    ASSERT_EQ(status.check_1.ended_ms, started_at + SINGLE_SOLENOID_VALIDATION_DELAY_MS);
    ASSERT_EQ(status.check_2.result, SolenoidCheckResult_e::NOT_STARTED);
#endif

    system.resetTSActiveValues();
    update_solenoid_feedback(SOLENOIDS_OFF, 0, 0, 1);
    ASSERT_FALSE(system.startupCheckTSActive());
    ASSERT_FDC(fdc_commands.size() - 1, true, SOLENOIDS_BOTH_ON);
}

TEST(DriverlessSystem, OneSolenoidReportDoesNotPassAndLossClearsCommands)
{
    using namespace RDCConstants;
    reset_driverless_inputs();
    DriverlessSystem system = make_driverless_system();
    update_solenoid_feedback(SOLENOIDS_BOTH_ON, 0, 0, 1);
    ASSERT_FALSE(system.startupCheckTSActive());
    hold_command_feedback([&]() { EXPECT_FALSE(system.startupCheckTSActive()); }, SOLENOIDS_BOTH_ON, 0, SOLENOID_SETTLE_MS);

    update_solenoid_feedback(SOLENOID_1_ON, 500, 500, 1);
    ASSERT_FALSE(system.startupCheckTSActive());
    current_millis += SOLENOID_FEEDBACK_TIMEOUT_MS - 1;
    ASSERT_FALSE(system.startupCheckTSActive());
    ASSERT_FDC(fdc_commands.size() - 1, true, SOLENOID_1_ON);
    current_millis += 2;
    ASSERT_FALSE(system.startupCheckTSActive());
    ASSERT_FDC(fdc_commands.size() - 1, false, SOLENOIDS_OFF);
}

TEST(DriverlessSystem, CancellingAnActiveCheckRecordsFailureAndClearsBothCoils)
{
    using namespace RDCConstants;
    reset_driverless_inputs();
    DriverlessSystem system = make_driverless_system();
    update_solenoid_feedback(SOLENOIDS_BOTH_ON, 0, 0, 1);
    ASSERT_FALSE(system.startupCheckTSActive());
    hold_command_feedback([&]() { EXPECT_FALSE(system.startupCheckTSActive()); }, SOLENOIDS_BOTH_ON, 0, SOLENOID_SETTLE_MS);
    ASSERT_FDC(fdc_commands.size() - 1, true, SOLENOID_1_ON);

    ++current_millis;
    system.cancelSolenoidChecks();
    ASSERT_FDC(fdc_commands.size() - 1, false, SOLENOIDS_OFF);
    ASSERT_FALSE(system.startupCheckTSActive());
#if RDC_DEBUG_PRINT
    ASSERT_EQ(system.getStartupDiagnostics().check_1.result, SolenoidCheckResult_e::FAIL);
    ASSERT_EQ(system.getStartupDiagnostics().check_1.ended_ms, current_millis);
#endif
}

TEST(DriverlessEvaluation, StartupSequenceReachesDriving)
{
    reset_driverless_inputs();
    DriverlessSystem system = make_driverless_system();
    DriverlessStateMachine state_machine = DriverlessStateMachine(
        mock_eval_dsms_on,
        mock_eval_vehicle_state,
        etl::delegate<bool()>::create<DriverlessSystem, &DriverlessSystem::startupCheckNoTS>(system),
        etl::delegate<bool()>::create<DriverlessSystem, &DriverlessSystem::startupCheckTSActive>(system),
        mock_eval_ebs_pressure_ok,
        etl::delegate<void()>::create<DriverlessSystem, &DriverlessSystem::resetNoTSValues>(system),
        etl::delegate<void()>::create<DriverlessSystem, &DriverlessSystem::resetTSActiveValues>(system));

    eval_dsms_on = true;
    eval_vehicle_state = VehicleState_e::TRACTIVE_SYSTEM_NOT_ACTIVE;
    supervisor_ok = true;
    current_millis = 1000;
    ASSERT_EQ(state_machine.tickStateMachine(current_millis), DriverlessSystemState_e::STARTUP_NO_TS);
    ASSERT_TRUE(fdc_commands.empty());

    ASSERT_EQ(state_machine.tickStateMachine(current_millis), DriverlessSystemState_e::STARTUP_NO_TS);
    ASSERT_FDC(0, false, 0);

    supervisor_ok = false;
    current_millis = 1000 + RDCConstants::STARTUP_WATCHDOG_CHECK_DELAY_MS;
    ASSERT_EQ(state_machine.tickStateMachine(current_millis), DriverlessSystemState_e::STARTUP_NO_TS);

    current_millis += 1;
    ASSERT_EQ(state_machine.tickStateMachine(current_millis), DriverlessSystemState_e::STARTUP_NO_TS);
    ASSERT_FDC(fdc_commands.size() - 1, true, 0);

    eval_vehicle_state = VehicleState_e::TRACTIVE_SYSTEM_ACTIVE;
    current_millis += 50;
    ASSERT_EQ(state_machine.tickStateMachine(current_millis), DriverlessSystemState_e::STARTUP_TS_ACTIVE);

    using namespace RDCConstants;
    constexpr uint16_t above = BRAKE_FLUID_PRESSURE_THRESHOLD_PSI + 1;
    update_solenoid_feedback(SOLENOIDS_OFF, 0, 0, 5);
    ASSERT_EQ(state_machine.tickStateMachine(current_millis), DriverlessSystemState_e::STARTUP_TS_ACTIVE);
    ASSERT_FDC(fdc_commands.size() - 1, true, SOLENOIDS_BOTH_ON);

    auto startup_tick = [&]() { EXPECT_EQ(state_machine.tickStateMachine(current_millis), DriverlessSystemState_e::STARTUP_TS_ACTIVE); };
    hold_command_feedback(startup_tick, SOLENOIDS_BOTH_ON, 0, SOLENOID_SETTLE_MS);
    hold_command_feedback(startup_tick, SOLENOID_1_ON, above, SOLENOID_MIN_WAIT_MS);
    hold_command_feedback(startup_tick, SOLENOIDS_BOTH_ON, 0, SOLENOID_SETTLE_MS);
    hold_command_feedback(startup_tick, SOLENOID_2_ON, above, SOLENOID_MIN_WAIT_MS - 1);
    update_solenoid_feedback(SOLENOID_2_ON, above, above, 1);
    ASSERT_EQ(state_machine.tickStateMachine(current_millis), DriverlessSystemState_e::READY);
    ASSERT_FDC(fdc_commands.size() - 1, true, SOLENOIDS_BOTH_ON);

    eval_vehicle_state = VehicleState_e::READY_TO_DRIVE;
    ASSERT_EQ(state_machine.tickStateMachine(current_millis), DriverlessSystemState_e::DRIVING);

    ebs_data.pressure_1 = 0;
    ebs_data.pressure_2 = 0;
    ASSERT_EQ(state_machine.tickStateMachine(current_millis), DriverlessSystemState_e::EMERGENCY);
}

TEST(DriverlessEvaluation, DsmsOffDuringStartupIsOff)
{
    reset_driverless_inputs();
    DriverlessSystem system = make_driverless_system();
    DriverlessStateMachine state_machine = DriverlessStateMachine(
        mock_eval_dsms_on,
        mock_eval_vehicle_state,
        etl::delegate<bool()>::create<DriverlessSystem, &DriverlessSystem::startupCheckNoTS>(system),
        etl::delegate<bool()>::create<DriverlessSystem, &DriverlessSystem::startupCheckTSActive>(system),
        mock_eval_ebs_pressure_ok,
        etl::delegate<void()>::create<DriverlessSystem, &DriverlessSystem::resetNoTSValues>(system),
        etl::delegate<void()>::create<DriverlessSystem, &DriverlessSystem::resetTSActiveValues>(system));

    eval_dsms_on = true;
    supervisor_ok = true;
    current_millis = 1000;
    ASSERT_EQ(state_machine.tickStateMachine(current_millis), DriverlessSystemState_e::STARTUP_NO_TS);
    ASSERT_EQ(state_machine.tickStateMachine(current_millis), DriverlessSystemState_e::STARTUP_NO_TS);

    const size_t commands_before_dsms_opened = fdc_commands.size();
    eval_dsms_on = false;
    ASSERT_EQ(state_machine.tickStateMachine(current_millis), DriverlessSystemState_e::OFF);
    ASSERT_EQ(fdc_commands.size(), commands_before_dsms_opened);
}
