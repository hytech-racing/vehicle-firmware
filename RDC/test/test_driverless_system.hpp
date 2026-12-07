#include "DriverlessStateMachine.hpp"
#include "DriverlessSystem.hpp"
#include "RDC_Constants.hpp"

#include <gtest/gtest.h>
#include <stddef.h>
#include <vector>

struct FdcCommand
{
    bool toggle;
    SolenoidState_s solenoids;
};

constexpr SolenoidState_s both_off{};
constexpr SolenoidState_s only_solenoid_1_on{true, false};
constexpr SolenoidState_s only_solenoid_2_on{false, true};
constexpr SolenoidState_s both_on{true, true};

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

void record_fdc_command(bool toggle, SolenoidState_s solenoids)
{
    fdc_commands.push_back(FdcCommand{toggle, solenoids});
}

#define ASSERT_FDC(index, expected_toggle, expected_solenoids)                                                                                                 \
    do                                                                                                                                                         \
    {                                                                                                                                                          \
        const auto command_index = static_cast<size_t>(index);                                                                                                 \
        ASSERT_LT(command_index, fdc_commands.size());                                                                                                         \
        const auto& command = fdc_commands[command_index];                                                                                                     \
        ASSERT_EQ(command.toggle, (expected_toggle));                                                                                                          \
        ASSERT_EQ(command.solenoids.solenoid_1_on, (expected_solenoids).solenoid_1_on);                                                                        \
        ASSERT_EQ(command.solenoids.solenoid_2_on, (expected_solenoids).solenoid_2_on);                                                                        \
    } while (0)

etl::delegate<void(bool, SolenoidState_s)> mock_command_fdc = etl::delegate<void(bool, SolenoidState_s)>::create<record_fdc_command>();

etl::delegate<DriverlessMission_e()> mock_mission = etl::delegate<DriverlessMission_e()>::create([]() -> DriverlessMission_e { return mission; });

etl::delegate<EBSData_s()> mock_ebs_data = etl::delegate<EBSData_s()>::create([]() -> EBSData_s { return ebs_data; });

etl::delegate<bool()> mock_supervisor_ok = etl::delegate<bool()>::create([]() -> bool { return supervisor_ok; });

etl::delegate<BrakeFluidPressureData_s()> mock_brake_data =
    etl::delegate<BrakeFluidPressureData_s()>::create([]() -> BrakeFluidPressureData_s { return brake_data; });

etl::delegate<bool()> mock_eval_dsms_on = etl::delegate<bool()>::create([]() -> bool { return eval_dsms_on; });

etl::delegate<VehicleState_e()> mock_eval_vehicle_state = etl::delegate<VehicleState_e()>::create([]() -> VehicleState_e { return eval_vehicle_state; });

etl::delegate<bool()> mock_eval_ebs_pressure_ok = etl::delegate<bool()>::create(
    []() -> bool
    { return ebs_data.pressure_1 > RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI && ebs_data.pressure_2 > RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI; });

DriverlessSystem make_driverless_system()
{
    return DriverlessSystem(mock_command_fdc, mock_mission, mock_ebs_data, mock_supervisor_ok, mock_brake_data);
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
    ASSERT_FALSE(system.startupCheckNoTS(current_millis));
    ASSERT_TRUE(fdc_commands.empty());

    mission = DriverlessMission_e::ACCELERATION;
    ebs_data.pressure_1 = RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI - 1;
    ASSERT_FALSE(system.startupCheckNoTS(current_millis));
    ASSERT_TRUE(fdc_commands.empty());

    ebs_data.pressure_1 = RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI + 1;
    ebs_data.pressure_2 = RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI - 1;
    ASSERT_FALSE(system.startupCheckNoTS(current_millis));
    ASSERT_TRUE(fdc_commands.empty());

    // Pressure equal to the threshold passes the air-pressure gate and reaches the watchdog check.
    ebs_data.pressure_1 = RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI;
    ebs_data.pressure_2 = RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI;
    ASSERT_FALSE(system.startupCheckNoTS(current_millis));
    ASSERT_EQ(fdc_commands.size(), 1u);
    ASSERT_FDC(0, false, both_off);
}

TEST(DriverlessSystem, StartupNoTsRequiresSupervisorToDropAfterDelay)
{
    reset_driverless_inputs();
    DriverlessSystem system = make_driverless_system();

    current_millis = 50000;
    supervisor_ok = false;
    ASSERT_FALSE(system.startupCheckNoTS(current_millis));
    ASSERT_TRUE(fdc_commands.empty());

    supervisor_ok = true;
    current_millis = 1000;
    ASSERT_FALSE(system.startupCheckNoTS(current_millis));
    ASSERT_FDC(0, false, both_off);

    // While the supervisor is still ok the timer restarts, and the check keeps the watchdog stopped.
    current_millis = 1000 + RDCConstants::STARTUP_WATCHDOG_CHECK_DELAY_MS;
    ASSERT_FALSE(system.startupCheckNoTS(current_millis));
    ASSERT_EQ(fdc_commands.size(), 2u);
    ASSERT_FDC(1, false, both_off);

    supervisor_ok = false;
    const unsigned long supervisor_dropped_at = current_millis;
    current_millis = supervisor_dropped_at + RDCConstants::STARTUP_WATCHDOG_CHECK_DELAY_MS;
    ASSERT_FALSE(system.startupCheckNoTS(current_millis));
    ASSERT_EQ(fdc_commands.size(), 2u);

    current_millis = supervisor_dropped_at + RDCConstants::STARTUP_WATCHDOG_CHECK_DELAY_MS + 1;
    ASSERT_TRUE(system.startupCheckNoTS(current_millis));
    ASSERT_EQ(fdc_commands.size(), 3u);
    ASSERT_FDC(2, true, both_off);

    // A later sample that still shows the supervisor failed stays passed and commands the watchdog back on.
    current_millis += 10;
    ASSERT_TRUE(system.startupCheckNoTS(current_millis));
    ASSERT_FDC(3, true, both_off);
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
    ASSERT_FALSE(system.startupCheckNoTS(current_millis));

    supervisor_ok = false;
    current_millis = 1000 + RDCConstants::STARTUP_WATCHDOG_CHECK_DELAY_MS + 1;
    ASSERT_TRUE(system.startupCheckNoTS(current_millis));
}

TEST(DriverlessSystem, ResetNoTsValuesRestartsWatchdogCheck)
{
    reset_driverless_inputs();
    DriverlessSystem system = make_driverless_system();

    supervisor_ok = true;
    current_millis = 1000;
    ASSERT_FALSE(system.startupCheckNoTS(current_millis));

    supervisor_ok = false;
    current_millis = 1000 + RDCConstants::STARTUP_WATCHDOG_CHECK_DELAY_MS + 1;
    ASSERT_TRUE(system.startupCheckNoTS(current_millis));

    system.resetNoTSValues();
    fdc_commands.clear();
    current_millis += RDCConstants::STARTUP_WATCHDOG_CHECK_DELAY_MS + 1;
    ASSERT_FALSE(system.startupCheckNoTS(current_millis));
    ASSERT_TRUE(fdc_commands.empty());

    supervisor_ok = true;
    ASSERT_FALSE(system.startupCheckNoTS(current_millis));
    ASSERT_FDC(0, false, both_off);

    supervisor_ok = false;
    current_millis += RDCConstants::STARTUP_WATCHDOG_CHECK_DELAY_MS;
    ASSERT_FALSE(system.startupCheckNoTS(current_millis));
    current_millis += 1;
    ASSERT_TRUE(system.startupCheckNoTS(current_millis));
    ASSERT_FDC(1, true, both_off);
}

void update_solenoid_feedback(SolenoidState_s reported, uint16_t front, uint16_t rear, unsigned long advance_ms)
{
    current_millis += advance_ms;
    const auto& previous = ebs_data.reported_solenoids;
    const bool solenoids_changed = previous.solenoid_1_on != reported.solenoid_1_on || previous.solenoid_2_on != reported.solenoid_2_on;
    if (!ebs_data.received || solenoids_changed)
    {
        ebs_data.solenoid_state_since_millis = current_millis;
    }
    ebs_data.received = true;
    ebs_data.reported_solenoids = reported;
    ebs_data.pressure_last_recv_millis = current_millis;
    ebs_data.supervisor_ok = supervisor_ok = true;
    set_brake_pressure(front, rear);
    brake_data.received = true;
    brake_data.last_recv_millis = current_millis;
}

template <typename Tick>
void hold_command_feedback(Tick tick, SolenoidState_s reported, uint16_t pressure, unsigned long dwell_ms)
{
    constexpr unsigned long sample_period_ms = 50;
    update_solenoid_feedback(reported, pressure, pressure, 1);
    tick();
    for (unsigned long elapsed_ms = 0; elapsed_ms < dwell_ms; elapsed_ms += sample_period_ms)
    {
        const unsigned long remaining_ms = dwell_ms - elapsed_ms;
        const unsigned long advance_ms = remaining_ms < sample_period_ms ? remaining_ms : sample_period_ms;
        update_solenoid_feedback(reported, pressure, pressure, advance_ms);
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

    update_solenoid_feedback(both_on, above, above, 0);
    ASSERT_FALSE(system.startupCheckTSActive(current_millis));
    ASSERT_FDC(0, true, both_on);

    hold_command_feedback([&]() { EXPECT_FALSE(system.startupCheckTSActive(current_millis)); }, both_on, above, BOTH_SOLENOIDS_ON_HOLD_MS);
    ASSERT_FDC(fdc_commands.size() - 1, true, only_solenoid_1_on);

    // Fresh brake pressure without the required valve combination cannot pass check 1.
    hold_command_feedback([&]() { EXPECT_FALSE(system.startupCheckTSActive(current_millis)); }, both_on, above, BRAKE_CHECK_HOLD_MS);
    ASSERT_FDC(fdc_commands.size() - 1, true, only_solenoid_1_on);

    hold_command_feedback([&]() { EXPECT_FALSE(system.startupCheckTSActive(current_millis)); }, only_solenoid_1_on, above, BRAKE_CHECK_HOLD_MS);
    ASSERT_FDC(fdc_commands.size() - 1, true, both_on);

    // The old combination cannot satisfy the settling phase.
    hold_command_feedback([&]() { EXPECT_FALSE(system.startupCheckTSActive(current_millis)); }, only_solenoid_1_on, above, BOTH_SOLENOIDS_ON_HOLD_MS);
    ASSERT_FDC(fdc_commands.size() - 1, true, both_on);

    hold_command_feedback([&]() { EXPECT_FALSE(system.startupCheckTSActive(current_millis)); }, both_on, above, BOTH_SOLENOIDS_ON_HOLD_MS);
    ASSERT_FDC(fdc_commands.size() - 1, true, only_solenoid_2_on);

    bool done = false;
    hold_command_feedback([&]() { done = system.startupCheckTSActive(current_millis); }, only_solenoid_2_on, above, BRAKE_CHECK_HOLD_MS - 1);
    ASSERT_FALSE(done);
    update_solenoid_feedback(only_solenoid_2_on, above, above, 1);
    ASSERT_TRUE(system.startupCheckTSActive(current_millis));
    ASSERT_FDC(fdc_commands.size() - 1, true, both_on);

    const auto status = system.getStartupDiagnostics();
    ASSERT_EQ(status.phase, SolenoidStartupPhase_e::COMPLETE);
    ASSERT_EQ(status.check_1.result, SolenoidCheckResult_e::PASS);
    ASSERT_EQ(status.check_2.result, SolenoidCheckResult_e::PASS);
    ASSERT_GE(status.check_2.started_ms - status.check_1.ended_ms, BOTH_SOLENOIDS_ON_HOLD_MS);

    const auto commands_at_completion = fdc_commands.size();
    ASSERT_TRUE(system.startupCheckTSActive(current_millis));
    ASSERT_EQ(fdc_commands.size(), commands_at_completion);
    ASSERT_FDC(fdc_commands.size() - 1, true, both_on);
}

TEST(DriverlessSystem, IncorrectFeedbackTimesOutAndFailureStaysLatched)
{
    using namespace RDCConstants;
    reset_driverless_inputs();
    DriverlessSystem system = make_driverless_system();
    update_solenoid_feedback(both_on, 0, 0, 1);
    ASSERT_FALSE(system.startupCheckTSActive(current_millis));
    hold_command_feedback([&]() { EXPECT_FALSE(system.startupCheckTSActive(current_millis)); }, both_on, 0, BOTH_SOLENOIDS_ON_HOLD_MS);
    ASSERT_FDC(fdc_commands.size() - 1, true, only_solenoid_1_on);
    const unsigned long started_at = current_millis;

    while (current_millis - started_at < SOLENOID_VALIDATION_TIMEOUT_MS)
    {
        update_solenoid_feedback(both_on, 500, 500, 50);
        ASSERT_FALSE(system.startupCheckTSActive(current_millis));
    }
    ASSERT_FDC(fdc_commands.size() - 1, false, both_off);

    update_solenoid_feedback(only_solenoid_1_on, 500, 500, 1);
    ASSERT_FALSE(system.startupCheckTSActive(current_millis));
    ASSERT_FDC(fdc_commands.size() - 1, false, both_off);
    const auto status = system.getStartupDiagnostics();
    ASSERT_EQ(status.check_1.result, SolenoidCheckResult_e::FAIL);
    ASSERT_EQ(status.check_1.started_ms, started_at);
    ASSERT_EQ(status.check_1.ended_ms, started_at + SOLENOID_VALIDATION_TIMEOUT_MS);
    ASSERT_EQ(status.check_2.result, SolenoidCheckResult_e::NOT_STARTED);

    system.resetTSActiveValues();
    update_solenoid_feedback(both_off, 0, 0, 1);
    ASSERT_FALSE(system.startupCheckTSActive(current_millis));
    ASSERT_FDC(fdc_commands.size() - 1, true, both_on);
}

TEST(DriverlessSystem, OneSolenoidReportDoesNotPassAndLossClearsCommands)
{
    using namespace RDCConstants;
    reset_driverless_inputs();
    DriverlessSystem system = make_driverless_system();
    update_solenoid_feedback(both_on, 0, 0, 1);
    ASSERT_FALSE(system.startupCheckTSActive(current_millis));
    hold_command_feedback([&]() { EXPECT_FALSE(system.startupCheckTSActive(current_millis)); }, both_on, 0, BOTH_SOLENOIDS_ON_HOLD_MS);

    update_solenoid_feedback(only_solenoid_1_on, 500, 500, 1);
    ASSERT_FALSE(system.startupCheckTSActive(current_millis));
    current_millis += EBS_FEEDBACK_TIMEOUT_MS - 1;
    ASSERT_FALSE(system.startupCheckTSActive(current_millis));
    ASSERT_FDC(fdc_commands.size() - 1, true, only_solenoid_1_on);
    current_millis += 2;
    ASSERT_FALSE(system.startupCheckTSActive(current_millis));
    ASSERT_FDC(fdc_commands.size() - 1, false, both_off);
}

TEST(DriverlessSystem, CancellingAnActiveCheckRecordsFailureAndClearsBothCoils)
{
    using namespace RDCConstants;
    reset_driverless_inputs();
    DriverlessSystem system = make_driverless_system();
    update_solenoid_feedback(both_on, 0, 0, 1);
    ASSERT_FALSE(system.startupCheckTSActive(current_millis));
    hold_command_feedback([&]() { EXPECT_FALSE(system.startupCheckTSActive(current_millis)); }, both_on, 0, BOTH_SOLENOIDS_ON_HOLD_MS);
    ASSERT_FDC(fdc_commands.size() - 1, true, only_solenoid_1_on);

    ++current_millis;
    system.cancelSolenoidChecks(current_millis);
    ASSERT_FDC(fdc_commands.size() - 1, false, both_off);
    ASSERT_FALSE(system.startupCheckTSActive(current_millis));
    ASSERT_EQ(system.getStartupDiagnostics().check_1.result, SolenoidCheckResult_e::FAIL);
    ASSERT_EQ(system.getStartupDiagnostics().check_1.ended_ms, current_millis);
}

TEST(DriverlessEvaluation, StartupSequenceReachesDriving)
{
    reset_driverless_inputs();
    DriverlessSystem system = make_driverless_system();
    DriverlessStateMachine state_machine = DriverlessStateMachine(
        mock_eval_dsms_on,
        mock_eval_vehicle_state,
        etl::delegate<bool(unsigned long)>::create<DriverlessSystem, &DriverlessSystem::startupCheckNoTS>(system),
        etl::delegate<bool(unsigned long)>::create<DriverlessSystem, &DriverlessSystem::startupCheckTSActive>(system),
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
    ASSERT_FDC(0, false, both_off);

    supervisor_ok = false;
    current_millis = 1000 + RDCConstants::STARTUP_WATCHDOG_CHECK_DELAY_MS;
    ASSERT_EQ(state_machine.tickStateMachine(current_millis), DriverlessSystemState_e::STARTUP_NO_TS);

    current_millis += 1;
    ASSERT_EQ(state_machine.tickStateMachine(current_millis), DriverlessSystemState_e::STARTUP_NO_TS);
    ASSERT_FDC(fdc_commands.size() - 1, true, both_off);

    eval_vehicle_state = VehicleState_e::TRACTIVE_SYSTEM_ACTIVE;
    current_millis += 50;
    ASSERT_EQ(state_machine.tickStateMachine(current_millis), DriverlessSystemState_e::STARTUP_TS_ACTIVE);

    using namespace RDCConstants;
    constexpr uint16_t above = BRAKE_FLUID_PRESSURE_THRESHOLD_PSI + 1;
    update_solenoid_feedback(both_off, 0, 0, 5);
    ASSERT_EQ(state_machine.tickStateMachine(current_millis), DriverlessSystemState_e::STARTUP_TS_ACTIVE);
    ASSERT_FDC(fdc_commands.size() - 1, true, both_on);

    auto startup_tick = [&]()
    {
        EXPECT_EQ(state_machine.tickStateMachine(current_millis), DriverlessSystemState_e::STARTUP_TS_ACTIVE);
    };
    hold_command_feedback(startup_tick, both_on, 0, BOTH_SOLENOIDS_ON_HOLD_MS);
    hold_command_feedback(startup_tick, only_solenoid_1_on, above, BRAKE_CHECK_HOLD_MS);
    hold_command_feedback(startup_tick, both_on, 0, BOTH_SOLENOIDS_ON_HOLD_MS);
    hold_command_feedback(startup_tick, only_solenoid_2_on, above, BRAKE_CHECK_HOLD_MS - 1);
    update_solenoid_feedback(only_solenoid_2_on, above, above, 1);
    ASSERT_EQ(state_machine.tickStateMachine(current_millis), DriverlessSystemState_e::READY);
    ASSERT_FDC(fdc_commands.size() - 1, true, both_on);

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
        etl::delegate<bool(unsigned long)>::create<DriverlessSystem, &DriverlessSystem::startupCheckNoTS>(system),
        etl::delegate<bool(unsigned long)>::create<DriverlessSystem, &DriverlessSystem::startupCheckTSActive>(system),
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
