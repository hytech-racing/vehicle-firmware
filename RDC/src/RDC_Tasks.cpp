#include "RDC_Tasks.hpp"

#include "CoreRDCCANInterface.hpp"
#include "DriverlessStateMachine.hpp"
#include "ht_task.hpp"

namespace
{
    bool ebsOperational()
    {
        return FDCInterfaceInstance::instance().ebsOperational() && !RSSInterfaceInstance::instance().isEStopPressed();
    }

    bool isSolenoidControlState(DriverlessSystemState_e state)
    {
        return state == DriverlessSystemState_e::STARTUP_TS_ACTIVE || state == DriverlessSystemState_e::READY || state == DriverlessSystemState_e::DRIVING;
    }
} // namespace

void initializeAllInterfaces()
{
    DrivebrainInterfaceInstance::create();
    FDCInterfaceInstance::create(sys_time::hal_millis(), RDCConstants::EBS_HEARTBEAT_TIMEOUT_MS);
    RSSInterfaceInstance::create(RDCConstants::RSS_NODE_ID);
    CANInterfacesInstance::create(DrivebrainInterfaceInstance::instance(), FDCInterfaceInstance::instance(), RSSInterfaceInstance::instance());

    CoreRDCCANInterfaceInstance::create(
        etl::delegate<void(CANInterfaces_s&, const CAN_message_t&, unsigned long, CANInterfaceType_e)>::create<RDCCANInterfaceImpl::RDCRecvSwitch>(),
        RDCConstants::DRIVERLESS_CAN_BAUDRATE);

    // DSSI
    DSSIInterfaceInstance::create(PinAssignments::DSSI_PIN_YELLOW, PinAssignments::DSSI_PIN_BLUE);
    // ADC Setup
    ADCInterfaceParams_s adc_params = {
        .pinouts =
            {.ebs_ctrl_ext_pin = 0,
             .ebs_supply_rss_ext_pin = 1,
             .ebs_supply_out_pin = 2,
             .shdn_l_pin = 3,
             .shdn_n_pin = 4,
             .ds_shdn_m_pin = 5,
             .dsms_active_ext_pin = 6,
             .shdn_ds_ok_pin = 7,
             .shdn_m_pin = 10,

             .strain_gauge_1_pin = A4,
             .strain_gauge_2_pin = A3,
             .strain_gauge_3_pin = A2,
             .strain_gauge_4_pin = A1,
             .strain_gauge_5_pin = A0},

        .channels =
            {.ebs_ctrl_ext_channel = 0,
             .ebs_supply_rss_ext_channel = 1,
             .ebs_supply_out_channel = 2,
             .shdn_l_channel = 3,
             .shdn_n_channel = 4,
             .ds_shdn_m_channel = 5,
             .dsms_active_ext_channel = 6,
             .shdn_ds_ok_channel = 7,
             .shdn_m_channel = 8,

             .strain_gauge_1_channel = 9,
             .strain_gauge_2_channel = 10,
             .strain_gauge_3_channel = 11,
             .strain_gauge_4_channel = 12,
             .strain_gauge_5_channel = 13},

        .scales =
            {.ebs_ctrl_ext_scale = 1.0f,
             .ebs_supply_rss_ext_scale = 1.0f,
             .ebs_supply_out_scale = 1.0f,
             .shdn_l_scale = 1.0f,
             .shdn_n_scale = 1.0f,
             .ds_shdn_m_scale = 1.0f,
             .dsms_active_ext_scale = 1.0f,
             .shdn_ds_ok_scale = 1.0f,
             .shdn_m_scale = 1.0f,

             .strain_gauge_1_scale = 1.0f,
             .strain_gauge_2_scale = 1.0f,
             .strain_gauge_3_scale = 1.0f,
             .strain_gauge_4_scale = 1.0f,
             .strain_gauge_5_scale = 1.0f},

        .offsets = {
            .ebs_ctrl_ext_offset = 0.0f,
            .ebs_supply_rss_ext_offset = 0.0f,
            .ebs_supply_out_offset = 0.0f,
            .shdn_l_offset = 0.0f,
            .shdn_n_offset = 0.0f,
            .ds_shdn_m_offset = 0.0f,
            .dsms_active_ext_offset = 0.0f,
            .shdn_ds_ok_offset = 0.0f,
            .shdn_m_offset = 0.0f,

            .strain_gauge_1_offset = 0.0f,
            .strain_gauge_2_offset = 0.0f,
            .strain_gauge_3_offset = 0.0f,
            .strain_gauge_4_offset = 0.0f,
            .strain_gauge_5_offset = 0.0f}};
    ADCInterfaceInstance::create(adc_params);
}

void initializeDriverless()
{

    DriverlessSystemInstance::create(
        etl::delegate<void(bool, SolenoidState_s)>::create<FDCInterface, &FDCInterface::setFDCControl>(FDCInterfaceInstance::instance()),
        etl::delegate<DriverlessMission_e()>::create<FDCInterface, &FDCInterface::getDriverlessMision>(FDCInterfaceInstance::instance()),
        etl::delegate<EBSData_s()>::create<FDCInterface, &FDCInterface::getEbsData>(FDCInterfaceInstance::instance()),
        etl::delegate<bool()>::create<FDCInterface, &FDCInterface::getEbsSupervisorStatus>(FDCInterfaceInstance::instance()),
        etl::delegate<BrakeFluidPressureData_s()>::create<FDCInterface, &FDCInterface::getBrakeData>(FDCInterfaceInstance::instance()));

    DriverlessStateMachineInstance::create(
        etl::delegate<bool()>::create<ADCInterface, &ADCInterface::getDsmsActiveExt>(ADCInterfaceInstance::instance()),
        etl::delegate<VehicleState_e()>::create<DrivebrainInterface, &DrivebrainInterface::getFreshVehicleState>(DrivebrainInterfaceInstance::instance()),
        etl::delegate<bool(unsigned long)>::create<DriverlessSystem, &DriverlessSystem::startupCheckNoTS>(DriverlessSystemInstance::instance()),
        etl::delegate<bool(unsigned long)>::create<DriverlessSystem, &DriverlessSystem::startupCheckTSActive>(DriverlessSystemInstance::instance()),
        etl::delegate<bool()>::create<ebsOperational>(),
        etl::delegate<void()>::create<DriverlessSystem, &DriverlessSystem::resetNoTSValues>(DriverlessSystemInstance::instance()),
        etl::delegate<void()>::create<DriverlessSystem, &DriverlessSystem::resetTSActiveValues>(DriverlessSystemInstance::instance()));
}

HT_TASK::TaskResponse handleSendAllCanData(const unsigned long& sysMicros, const HT_TASK::TaskInfo& task_info)
{
    CoreRDCCANInterfaceInstance::instance().sendAllCanMsgs();
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse enqueueFDCControlDVState(const unsigned long& sysMicros, const HT_TASK::TaskInfo& task_info)
{
    const auto state = DriverlessStateMachineInstance::instance().getState();
    const auto vehicle_state = DrivebrainInterfaceInstance::instance().getFreshVehicleState();
    const auto control = FDCInterfaceInstance::instance().getFDCControl();
    const bool startup = state == DriverlessSystemState_e::STARTUP_TS_ACTIVE && vehicle_state == VehicleState_e::TRACTIVE_SYSTEM_ACTIVE;
    const bool ready = state == DriverlessSystemState_e::READY
                       && (vehicle_state == VehicleState_e::TRACTIVE_SYSTEM_ACTIVE
                           || vehicle_state == VehicleState_e::WANTING_READY_TO_DRIVE
                           || vehicle_state == VehicleState_e::READY_TO_DRIVE);
    const bool driving = state == DriverlessSystemState_e::DRIVING && vehicle_state == VehicleState_e::READY_TO_DRIVE;
    const bool dsms_on = ADCInterfaceInstance::instance().getDsmsActiveExt();
    const bool allow_coils = dsms_on && (startup || ready || driving) && ebsOperational();

    DRIVERLESS_STATUS_AND_STARTUP_t dv_status{};
    dv_status.continue_toggle_supervisor = dsms_on
                                           && control.toggle_watchdog
                                           && !RSSInterfaceInstance::instance().isEStopPressed()
                                           && (state == DriverlessSystemState_e::STARTUP_NO_TS || allow_coils);
    dv_status.activate_ebs_solenoid_1 = allow_coils && control.requested_solenoids.solenoid_1_on;
    dv_status.activate_ebs_solenoid_2 = allow_coils && control.requested_solenoids.solenoid_2_on;
    dv_status.driverless_state = static_cast<uint8_t>(state);
    CoreRDCCANInterfaceInstance::instance().enqueueMsg(&dv_status, &Pack_DRIVERLESS_STATUS_AND_STARTUP_ht_can);
    FDCInterfaceInstance::instance().recordControlEnqueue(dv_status);
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse enqueueRSSOperatingMode(const unsigned long& sysMicros, const HT_TASK::TaskInfo& task_info)
{
    // create blank msg
    SET_OPERATING_MODE_t set_operating_mode_msg;
    set_operating_mode_msg.requested_state = OPERATIONAL_MODE_STATE;
    set_operating_mode_msg.target_node = RSSInterfaceInstance::instance().getNodeID();

    // pack and enqueue msg
    CoreRDCCANInterfaceInstance::instance().enqueueMsg(&set_operating_mode_msg, &Pack_SET_OPERATING_MODE_ht_can);
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse handleAsyncMain(const unsigned long& sysMicros, const HT_TASK::TaskInfo& task_info)
{
    /* Process the CAN messages we have received */
    CoreRDCCANInterfaceInstance::instance().processCANMessages(
        CANInterfacesInstance::instance(),
        sys_time::hal_millis(),
        CoreRDCCANInterfaceInstance::instance().recvSwitch,
        CANInterfaceType_e::RAUX);
    /* Collect data from ADC */
    ADCInterfaceInstance::instance().tick();
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse runTickStateMachine(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info)
{
    auto& state_machine = DriverlessStateMachineInstance::instance();
    const auto previous = state_machine.getState();
    const unsigned long curr_millis = sys_time::hal_millis();
    const auto state = state_machine.tickStateMachine(curr_millis);
    if (isSolenoidControlState(previous) && !isSolenoidControlState(state))
    {
        DriverlessSystemInstance::instance().cancelSolenoidChecks(curr_millis);
    }
    return HT_TASK::TaskResponse::YIELD;
};

HT_TASK::TaskResponse setDSSI(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info)
{
    DSSIInterfaceInstance::instance().setDSSI(sys_time::hal_millis(), DriverlessStateMachineInstance::instance().getState());
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse initWatchdog(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info)
{
    WatchdogInstance::create(RDCConstants::WATCHDOG_TIMEOUT_MS);
    pinMode(PinAssignments::WATCHDOG_PIN, OUTPUT);
    pinMode(PinAssignments::DS_SENSORS_OK_PIN, OUTPUT);
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse runKickWatchdog(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info)
{
    digitalWrite(PinAssignments::WATCHDOG_PIN, WatchdogInstance::instance().getRDCWatchdogState(sys_time::hal_millis()));
    digitalWrite(
        PinAssignments::DS_SENSORS_OK_PIN,
        true); // TODO: implement a function instead of true that validates the ds sensors are ok and sets the ds_sensors_ok pin to that.
    return HT_TASK::TaskResponse::YIELD;
}

namespace
{
    class DebugSnapshot : public Print
    {
      public:
        size_t write(uint8_t byte) override
        {
            if (_length == sizeof(_bytes))
            {
                setWriteError();
                return 0;
            }
            _bytes[_length++] = byte;
            return 1;
        }

        void field(const char* label, unsigned long value)
        {
            print(label);
            print(value);
        }

        void section(const char* title)
        {
            println();
            print("[");
            print(title);
            println("]");
        }

        void sendIfWritable()
        {
            // Only write when USB has room for the whole snapshot so logging cannot stall the watchdog.
            if (getWriteError() == 0 && Serial.availableForWrite() >= static_cast<int>(_length))
            {
                Serial.write(_bytes, _length);
            }
        }

      private:
        uint8_t _bytes[2304];
        size_t _length = 0;
    };

    void printBrakePressurePsi(DebugSnapshot& snapshot, uint16_t raw_pressure)
    {
        snapshot.print(((raw_pressure - 372.0f) / 4096.0f) * 2500.0f, 2);
    }

    void printBrakeSample(DebugSnapshot& snapshot, const BrakePressureCheckDiagnostics_s& check)
    {
        if (!check.evaluated)
        {
            snapshot.println(" sample=none");
            return;
        }
        snapshot.print(" sample_psi=[");
        printBrakePressurePsi(snapshot, check.pressures.brake_fluid_pressure_data_front);
        snapshot.print(",");
        printBrakePressurePsi(snapshot, check.pressures.brake_fluid_pressure_data_rear);
        snapshot.field("] above=", check.passed_threshold);
        snapshot.println();
    }

    const char* solenoidPhaseName(SolenoidStartupPhase_e phase)
    {
        switch (phase)
        {
        case SolenoidStartupPhase_e::NOT_STARTED:
            return "NOT_STARTED";
        case SolenoidStartupPhase_e::BOTH_ON_BEFORE_CHECK_1:
            return "BOTH_ON_INITIAL";
        case SolenoidStartupPhase_e::CHECK_1:
            return "CHECK_1";
        case SolenoidStartupPhase_e::BOTH_ON_BETWEEN_CHECKS:
            return "BOTH_ON_SETTLE";
        case SolenoidStartupPhase_e::CHECK_2:
            return "CHECK_2";
        case SolenoidStartupPhase_e::COMPLETE:
            return "COMPLETE";
        case SolenoidStartupPhase_e::FAILED:
            return "FAILED";
        }
        return "UNKNOWN";
    }

    void printSolenoidCheck(DebugSnapshot& snapshot, unsigned check_number, const SolenoidCheckResult_s& check, const BrakePressureCheckDiagnostics_s& pressure)
    {
        snapshot.field("  CHECK ", check_number);
        snapshot.print(" status=");
        switch (check.result)
        {
        case SolenoidCheckResult_e::NOT_STARTED:
            snapshot.println("NOT_STARTED");
            return;
        case SolenoidCheckResult_e::RUNNING:
            snapshot.print("RUNNING");
            break;
        case SolenoidCheckResult_e::PASS:
            snapshot.print("PASS");
            break;
        case SolenoidCheckResult_e::FAIL:
            snapshot.print("FAIL");
            break;
        }
        snapshot.field(" started_ms=", check.started_ms);
        if (check.result != SolenoidCheckResult_e::RUNNING)
        {
            snapshot.field(" ended_ms=", check.ended_ms);
        }
        printBrakeSample(snapshot, pressure);
    }

    void printInterlocks(DebugSnapshot& snapshot, const DrivebrainInterface& drivebrain, unsigned long now)
    {
        const auto& rss = RSSInterfaceInstance::instance();
        const auto rss_bits = rss.getStopDiagnostics();
        const bool vcr_received = drivebrain.receivedVehicleState();
        const auto vcr_age_ms = vcr_received ? now - drivebrain.getVehicleStateRecvMs() : 0;

        snapshot.section("INTERLOCKS");
        snapshot.field("  RSS  stop=", rss.isEStopPressed());
        snapshot.field(" bits=", rss_bits.stop_bit_1);
        snapshot.field("/", rss_bits.stop_bit_2);
        snapshot.field(" received=", rss_bits.received);
        snapshot.print(" rx_age_ms=");
        if (rss_bits.received)
        {
            snapshot.println(now - static_cast<unsigned long>(rss.getLastRecvMillis()));
        }
        else
        {
            snapshot.println("none");
        }

        snapshot.field("  VCR  stale=", vcr_received && vcr_age_ms > RDCConstants::VEHICLE_STATE_TIMEOUT_MS);
        snapshot.field(" received=", vcr_received);
        snapshot.field(" timeout_ms=", RDCConstants::VEHICLE_STATE_TIMEOUT_MS);
        snapshot.print(" rx_age_ms=");
        if (vcr_received)
        {
            snapshot.println(vcr_age_ms);
        }
        else
        {
            snapshot.println("none");
        }
    }
} // namespace

HT_TASK::TaskResponse debugPrint(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info)
{
    if (!Serial || Serial.availableForWrite() <= 0)
    {
        return HT_TASK::TaskResponse::YIELD;
    }

    DebugSnapshot snapshot;
    auto& adc = ADCInterfaceInstance::instance();

    const auto& sg1 = adc.getStrainGauge1();
    const auto& sg2 = adc.getStrainGauge2();
    const auto& sg3 = adc.getStrainGauge3();
    const auto& sg4 = adc.getStrainGauge4();
    const auto& sg5 = adc.getStrainGauge5();

    auto& state_machine = DriverlessStateMachineInstance::instance();
    const auto state = state_machine.getState();

    const char* state_name = "UNKNOWN";

    switch (state)
    {
    case DriverlessSystemState_e::OFF:
        state_name = "OFF";
        break;

    case DriverlessSystemState_e::STARTUP_NO_TS:
        state_name = "STARTUP_NO_TS";
        break;

    case DriverlessSystemState_e::STARTUP_TS_ACTIVE:
        state_name = "STARTUP_TS_ACTIVE";
        break;

    case DriverlessSystemState_e::READY:
        state_name = "READY";
        break;

    case DriverlessSystemState_e::DRIVING:
        state_name = "DRIVING";
        break;

    case DriverlessSystemState_e::FINISHED:
        state_name = "FINISHED";
        break;

    case DriverlessSystemState_e::EMERGENCY:
        state_name = "EMERGENCY";
        break;

    default:
        break;
    }

    auto& drivebrain = DrivebrainInterfaceInstance::instance();
    const auto vehicle_state = drivebrain.getVehicleState();
    const char* vehicle_state_name = "UNKNOWN";
    switch (vehicle_state)
    {
    case VehicleState_e::TRACTIVE_SYSTEM_NOT_ACTIVE:
        vehicle_state_name = "TRACTIVE_SYSTEM_NOT_ACTIVE";
        break;
    case VehicleState_e::TRACTIVE_SYSTEM_ACTIVE:
        vehicle_state_name = "TRACTIVE_SYSTEM_ACTIVE";
        break;
    case VehicleState_e::WANTING_READY_TO_DRIVE:
        vehicle_state_name = "WANTING_READY_TO_DRIVE";
        break;
    case VehicleState_e::READY_TO_DRIVE:
        vehicle_state_name = "READY_TO_DRIVE";
        break;
    case VehicleState_e::WANTING_RECALIBRATE_PEDALS:
        vehicle_state_name = "WANTING_RECALIBRATE_PEDALS";
        break;
    case VehicleState_e::RECALIBRATING_PEDALS:
        vehicle_state_name = "RECALIBRATING_PEDALS";
        break;
    case VehicleState_e::WANTING_RECALIBRATE_STEERING:
        vehicle_state_name = "WANTING_RECALIBRATE_STEERING";
        break;
    case VehicleState_e::RECALIBRATING_STEERING:
        vehicle_state_name = "RECALIBRATING_STEERING";
        break;
    default:
        break;
    }

    const auto& fdc = FDCInterfaceInstance::instance();
    const auto ebs = fdc.getEbsData();
    const auto brakes = fdc.getBrakeData();
    const auto control = fdc.getFDCControl();
    const auto& feedback = fdc.getDiagnostics();
    const auto startup = DriverlessSystemInstance::instance().getStartupDiagnostics();
    const auto mission = fdc.getDriverlessMision();
    const unsigned long now = sys_time::hal_millis();
    const bool dsms_on = adc.getDsmsActiveExt();
    const bool startup_air_ok =
        ebs.pressure_1 >= RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI && ebs.pressure_2 >= RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI;
    const bool brakes_pressurized = brakes.brake_fluid_pressure_data_front > RDCConstants::BRAKE_FLUID_PRESSURE_THRESHOLD_PSI
                                    && brakes.brake_fluid_pressure_data_rear > RDCConstants::BRAKE_FLUID_PRESSURE_THRESHOLD_PSI;

    snapshot.println();
    snapshot.field("====== RDC | t_ms=", now);
    snapshot.println(" ======");

    snapshot.section("STATE MACHINE");
    snapshot.print("  RDC     dv=");
    snapshot.print(state_name);
    snapshot.field(" dv_code=", static_cast<unsigned>(state));
    snapshot.field(" prev_dv_code=", static_cast<unsigned>(state_machine.getPreviousState()));
    snapshot.field(" dsms=", dsms_on);
    snapshot.println();
    snapshot.field("          entered_ms=", state_machine.getStateEnteredMs());
    snapshot.field(" transitions=", state_machine.getTransitionCount());
    snapshot.println();
    snapshot.field("  VCR     vehicle=", static_cast<unsigned>(vehicle_state));
    snapshot.print(" vehicle_state=");
    snapshot.println(vehicle_state_name);

    printInterlocks(snapshot, drivebrain, now);

    snapshot.section("FDC INPUTS");
    snapshot.print("  EBS     air_psi=[");
    snapshot.print(ebs.pressure_1);
    snapshot.field(",", ebs.pressure_2);
    snapshot.print("]");
    snapshot.field(" supervisor_ok=", fdc.getEbsSupervisorStatus());
    snapshot.field(" ebs_engaged=", feedback.reported_ebs_engaged);
    snapshot.field(" ebs ok", DriverlessSystemInstance::instance().ebs_ok());
    snapshot.field(" fdc_pressure_ok=", feedback.reported_pressure_ok);
    snapshot.field(" air_pressure_ok=", fdc.getEbsPressureOk());
    snapshot.println(" via=getEbsPressureOk");
    snapshot.field("          rx_frames=", feedback.ebs_rx_frames);
    snapshot.field(" rx_age_ms=", feedback.ebs_rx_frames ? now - ebs.pressure_last_recv_millis : 0);
    snapshot.field(" heartbeat_timeout_ms=", fdc.getHeartbeatTimeoutMs());
    snapshot.field(" heartbeat_flag=", ebs.pressure_heartbeat_ok);
    snapshot.println();

    snapshot.print("  BRAKES ");
    if (brakes.received)
    {
        snapshot.print(" front_psi=");
        printBrakePressurePsi(snapshot, brakes.brake_fluid_pressure_data_front);
        snapshot.print(" rear_psi=");
        printBrakePressurePsi(snapshot, brakes.brake_fluid_pressure_data_rear);
    }
    else
    {
        snapshot.print(" pressure_psi=none");
    }
    snapshot.field(" rx_frames=", feedback.brake_rx_frames);
    snapshot.field(" rx_age_ms=", feedback.brake_rx_frames ? now - feedback.brake_last_rx_ms : 0);
    snapshot.println(" via=getBrakeData");

    snapshot.field("  MISSION effective=", static_cast<unsigned>(mission));
    snapshot.print(" can_raw=");
    if (feedback.mission_rx_frames)
    {
        snapshot.print(static_cast<unsigned>(fdc.getReceivedMission()));
    }
    else
    {
        snapshot.print("none");
    }
    snapshot.field(" rx_frames=", feedback.mission_rx_frames);
    snapshot.field(" rx_age_ms=", feedback.mission_rx_frames ? now - feedback.mission_last_rx_ms : 0);
    snapshot.println();

    snapshot.section("FDC SOLENOIDS");
    snapshot.field("  CMD     toggle_supervisor=", control.toggle_watchdog);
    snapshot.field(" enqueue_calls=", feedback.control_enqueues);
    snapshot.field(" can_accepted=", feedback.control_can_accepted);
    snapshot.field(" can_rejected=", feedback.control_can_rejected);
    snapshot.println();

    for (unsigned i = 0; i < 2; ++i)
    {
        const auto& solenoid = feedback.solenoids[i];
        snapshot.field("  VALVE ", i + 1);
        snapshot.field("  requested_on=", i == 0 ? control.requested_solenoids.solenoid_1_on : control.requested_solenoids.solenoid_2_on);
        snapshot.field(" enqueued_on=", i == 0 ? feedback.last_enqueued_solenoids.solenoid_1_on : feedback.last_enqueued_solenoids.solenoid_2_on);
        snapshot.field(" reported_on=", solenoid.reported_on);
        snapshot.field(" reported_on_frames=", solenoid.reported_on_frames);
        snapshot.println();
        snapshot.field("          request_calls=", solenoid.request_calls);
        snapshot.field(" enqueue_calls=", solenoid.enqueue_calls);
        snapshot.field(" can_accepted=", solenoid.can_accepted);
        snapshot.field(" can_rejected=", solenoid.can_rejected);
        snapshot.println();
    }

    snapshot.section("DRIVERLESS STARTUP CHECKS");
    snapshot.field("  GATES   mission_ok=", mission != DriverlessMission_e::OFF);
    snapshot.field(" air_gate_ok=", startup_air_ok);
    snapshot.field(" no_ts_passed=", startup.no_ts_passed);
    snapshot.println();
    snapshot.field("  WDG     watchdog_seen_ok=", startup.watchdog_seen_ok);
    snapshot.field(" watchdog_start_ms=", startup.watchdog_start_ms);
    snapshot.field(" watchdog_elapsed_ms=", startup.watchdog_seen_ok ? now - startup.watchdog_start_ms : 0);
    snapshot.field(" watchdog_delay_ms=", RDCConstants::STARTUP_WATCHDOG_CHECK_DELAY_MS);
    snapshot.println();
    snapshot.field("  BRAKES  both_brakes_above_threshold=", brakes_pressurized);
    snapshot.field(" hydraulic_threshold_adc=", RDCConstants::BRAKE_FLUID_PRESSURE_THRESHOLD_PSI);
    snapshot.println();
    snapshot.print("  SEQUENCE phase=");
    snapshot.print(solenoidPhaseName(startup.phase));
    snapshot.field(" hold_ms=", RDCConstants::BRAKE_CHECK_HOLD_MS);
    snapshot.field(" settle_ms=", RDCConstants::BOTH_SOLENOIDS_ON_HOLD_MS);
    snapshot.field(" timeout_ms=", RDCConstants::SOLENOID_VALIDATION_TIMEOUT_MS);
    snapshot.println();
    printSolenoidCheck(snapshot, 1, startup.check_1, startup.solenoid_1_pressure_check);
    printSolenoidCheck(snapshot, 2, startup.check_2, startup.solenoid_2_pressure_check);

    snapshot.section("SHUTDOWN SENSES");
    snapshot.print("  EBS     ebs_ctrl=");
    snapshot.print(static_cast<int>(adc.getEBSCtrlExt()));

    snapshot.print(" ebs_rss=");
    snapshot.print(static_cast<int>(adc.getEBSSupplyRssExt()));

    snapshot.print(" ebs_out=");
    snapshot.println(static_cast<int>(adc.getEBSSupplyOut()));

    snapshot.print("  SDC     shdn_l=");
    snapshot.print(static_cast<int>(adc.getShdnL()));

    snapshot.print(" shdn_n=");
    snapshot.print(static_cast<int>(adc.getShdnN()));

    snapshot.print(" ds_shdn_m=");
    snapshot.print(static_cast<int>(adc.getDsShdnM()));

    snapshot.print(" dsms=");
    snapshot.print(static_cast<int>(adc.getDsmsActiveExt()));

    snapshot.print(" shdn_ds_ok=");
    snapshot.print(static_cast<int>(adc.getShdnDsOk()));

    snapshot.print(" shdn_m=");
    snapshot.println(static_cast<int>(adc.getShdnM()));

    snapshot.section("STRAIN GAUGES");
    snapshot.print("  RAW     ");

    snapshot.print("sg1=");
    snapshot.print(static_cast<int>(sg1.raw));

    snapshot.print(" sg2=");
    snapshot.print(static_cast<int>(sg2.raw));

    snapshot.print(" sg3=");
    snapshot.print(static_cast<int>(sg3.raw));

    snapshot.print(" sg4=");
    snapshot.print(static_cast<int>(sg4.raw));

    snapshot.print(" sg5=");
    snapshot.println(static_cast<int>(sg5.raw));

    snapshot.print("  CONV    ");

    snapshot.print("sg1=");
    snapshot.print(sg1.conversion, 2);

    snapshot.print(" sg2=");
    snapshot.print(sg2.conversion, 2);

    snapshot.print(" sg3=");
    snapshot.print(sg3.conversion, 2);

    snapshot.print(" sg4=");
    snapshot.print(sg4.conversion, 2);

    snapshot.print(" sg5=");
    snapshot.println(sg5.conversion, 2);
    snapshot.println("====== END RDC ======");

    snapshot.sendIfWritable();
    return HT_TASK::TaskResponse::YIELD;
}
