#include "RDC_Tasks.hpp"

#include "CoreRDCCANInterface.hpp"
#include "DriverlessStateMachine.hpp"
#include "ht_task.hpp"

void initializeAllInterfaces()
{
#if RDC_DEBUG_PRINT
    Serial.begin(RDCConstants::SERIAL_BAUDRATE);
#endif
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
        etl::delegate<void(bool, uint8_t)>::create<FDCInterface, &FDCInterface::setFDCControl>(FDCInterfaceInstance::instance()),
        etl::delegate<DriverlessMission_e()>::create<FDCInterface, &FDCInterface::getDriverlessMision>(FDCInterfaceInstance::instance()),
        etl::delegate<EBSData_s()>::create<FDCInterface, &FDCInterface::getEbsData>(FDCInterfaceInstance::instance()),
        etl::delegate<bool()>::create<FDCInterface, &FDCInterface::getEbsSupervisorStatus>(FDCInterfaceInstance::instance()),
        etl::delegate<unsigned long()>::create<sys_time::hal_millis>(),
        etl::delegate<BrakeFluidPressureData_s()>::create<FDCInterface, &FDCInterface::getBrakeData>(FDCInterfaceInstance::instance()));

    DriverlessStateMachineInstance::create(
        etl::delegate<bool()>::create<ADCInterface, &ADCInterface::getDsmsActiveExt>(ADCInterfaceInstance::instance()),
        etl::delegate<VehicleState_e()>::create<DrivebrainInterface, &DrivebrainInterface::getVehicleState>(DrivebrainInterfaceInstance::instance()),
        etl::delegate<bool()>::create<DriverlessSystem, &DriverlessSystem::startupCheckNoTS>(DriverlessSystemInstance::instance()),
        etl::delegate<bool()>::create<DriverlessSystem, &DriverlessSystem::startupCheckTSActive>(DriverlessSystemInstance::instance()),
        etl::delegate<bool()>::create<FDCInterface, &FDCInterface::getEbsPressureOk>(FDCInterfaceInstance::instance()),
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
    DRIVERLESS_STATUS_AND_STARTUP_t dv_status;
    dv_status.continue_toggle_supervisor = FDCInterfaceInstance::instance().getFDCControl().toggle_watchdog;
    switch (FDCInterfaceInstance::instance().getFDCControl().activate_ebs_solenoid_id)
    {
    case 1:
    {
        dv_status.activate_ebs_solenoid_1 = true;
        dv_status.activate_ebs_solenoid_2 = false;
        break;
    }
    case 2:
    {
        dv_status.activate_ebs_solenoid_1 = false;
        dv_status.activate_ebs_solenoid_2 = true;
        break;
    }
    default:
        dv_status.activate_ebs_solenoid_1 = false;
        dv_status.activate_ebs_solenoid_2 = false;
        break;
    }
    dv_status.driverless_state = static_cast<uint8_t>(DriverlessStateMachineInstance::instance().getState());
    CoreRDCCANInterfaceInstance::instance().enqueueMsg(&dv_status, &Pack_DRIVERLESS_STATUS_AND_STARTUP_ht_can);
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
    DriverlessStateMachineInstance::instance().tickStateMachine(sys_time::hal_millis());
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

#if RDC_DEBUG_PRINT
HT_TASK::TaskResponse debugPrint(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info)
{
    auto& adc = ADCInterfaceInstance::instance();

    const auto& sg1 = adc.getStrainGauge1();
    const auto& sg2 = adc.getStrainGauge2();
    const auto& sg3 = adc.getStrainGauge3();
    const auto& sg4 = adc.getStrainGauge4();
    const auto& sg5 = adc.getStrainGauge5();

    Serial.println();

    const auto state = DriverlessStateMachineInstance::instance().getState();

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

    const auto vehicle_state = DrivebrainInterfaceInstance::instance().getVehicleState();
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
    const unsigned long now = sys_time::hal_millis();

    // Driverless state
    Serial.print("t_ms=");
    Serial.print(now);

    Serial.print(" dv=");
    Serial.print(state_name);

    Serial.print(" vehicle=");
    Serial.print(static_cast<unsigned>(vehicle_state));

    Serial.print(" vehicle_state=");
    Serial.print(vehicle_state_name);

    Serial.print(" mission=");
    Serial.print(static_cast<unsigned>(fdc.getDriverlessMision()));

    Serial.print(" dsms=");
    Serial.println(static_cast<int>(adc.getDsmsActiveExt()));

    // EBS pressure and supervisor status
    Serial.print("air_psi=[");
    Serial.print(static_cast<unsigned long>(ebs.pressure_1));
    Serial.print(",");
    Serial.print(static_cast<unsigned long>(ebs.pressure_2));
    Serial.print("]");

    Serial.print(" supervisor_ok=");
    Serial.print(static_cast<int>(ebs.supervisor_ok));

    Serial.print(" ebs_rx_age_ms=");
    Serial.print(now - ebs.pressure_last_recv_millis);

    Serial.print(" air_pressure_ok=");
    Serial.println(static_cast<int>(fdc.getEbsPressureOk()));

    // Brake pressure and FDC commands
    Serial.print("brake_psi front=");
    Serial.print(static_cast<unsigned>(brakes.brake_fluid_pressure_data_front));

    Serial.print(" rear=");
    Serial.print(static_cast<unsigned>(brakes.brake_fluid_pressure_data_rear));

    Serial.print(" | FDC_CMD toggle_supervisor=");
    Serial.print(static_cast<int>(control.toggle_watchdog));

    Serial.print(" solenoid_id=");
    Serial.println(static_cast<unsigned>(control.activate_ebs_solenoid_id));

    // ADC digital signals
    Serial.print("ebs_ctrl=");
    Serial.print(static_cast<int>(adc.getEBSCtrlExt()));

    Serial.print(" ebs_rss=");
    Serial.print(static_cast<int>(adc.getEBSSupplyRssExt()));

    Serial.print(" ebs_out=");
    Serial.print(static_cast<int>(adc.getEBSSupplyOut()));

    Serial.print(" shdn_l=");
    Serial.print(static_cast<int>(adc.getShdnL()));

    Serial.print(" shdn_n=");
    Serial.print(static_cast<int>(adc.getShdnN()));

    Serial.print(" ds_shdn_m=");
    Serial.print(static_cast<int>(adc.getDsShdnM()));

    Serial.print(" dsms=");
    Serial.print(static_cast<int>(adc.getDsmsActiveExt()));

    Serial.print(" shdn_ds_ok=");
    Serial.print(static_cast<int>(adc.getShdnDsOk()));

    Serial.print(" shdn_m=");
    Serial.println(static_cast<int>(adc.getShdnM()));

    // Raw strain gauge readings
    Serial.print("SG_RAW: ");

    Serial.print("sg1=");
    Serial.print(static_cast<int>(sg1.raw));

    Serial.print(" sg2=");
    Serial.print(static_cast<int>(sg2.raw));

    Serial.print(" sg3=");
    Serial.print(static_cast<int>(sg3.raw));

    Serial.print(" sg4=");
    Serial.print(static_cast<int>(sg4.raw));

    Serial.print(" sg5=");
    Serial.println(static_cast<int>(sg5.raw));

    // Converted strain gauge readings
    Serial.print("SG_CONV: ");

    Serial.print("sg1=");
    Serial.print(sg1.conversion, 2);

    Serial.print(" sg2=");
    Serial.print(sg2.conversion, 2);

    Serial.print(" sg3=");
    Serial.print(sg3.conversion, 2);

    Serial.print(" sg4=");
    Serial.print(sg4.conversion, 2);

    Serial.print(" sg5=");
    Serial.println(sg5.conversion, 2);

    return HT_TASK::TaskResponse::YIELD;
}
#endif
