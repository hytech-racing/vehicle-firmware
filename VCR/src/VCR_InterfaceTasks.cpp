#include "VCR_InterfaceTasks.hpp"

void initialize_all_interfaces()
{
    Serial.begin(115200);
    SPI.begin();
    analogReadResolution(VCRInterfaces::ANALOG_RESOLUTION);

    /* ---------- Pin Setup ----------*/
    // Should these be in a specific interface?
    pinMode(VCRInterfaces::MOTOR_COOLING_CONTROL_PIN, OUTPUT);
    pinMode(VCRInterfaces::INVERTER_COOLING_CONTROL_PIN, OUTPUT);
    pinMode(VCRInterfaces::INVERTER_ENABLE_PIN, OUTPUT);
    pinMode(VCRInterfaces::BRAKELIGHT_CONTROL_PIN, OUTPUT);

    /* ---------- Watchdog Interface ---------- */
    WatchdogInterfaceInstance::create(WatchdogPinout_s{VCRInterfaces::WATCHDOG_PIN, VCRInterfaces::SOFTWARE_OK_PIN});
    WatchdogInterfaceInstance::instance().init();

    /* ---------- ACU Interface ---------- */
    ACUInterfaceInstance::create(sys_time::hal_millis(), VCRInterfaces::ACU_ACU_OK_MAX_HEARTBEAT_MS);

    /* ---------- ADC Interface ---------- */
    ADCInterfaceInstance::create(
        ADCPinout_s{
            .spi_cs_pin = VCRInterfaces::ADC_CS,
            .spi_miso_pin = VCRInterfaces::ADC_MISO,
            .spi_mosi_pin = VCRInterfaces::ADC_MOSI,
            .spi_sck_pin = VCRInterfaces::ADC_SCK,
            .spi_speed = VCRInterfaces::ADC_SPI_SPEED},
        ADCChannels_s{
            .shdn_vcr_ok_channel = VCRInterfaces::TEENSY_SHDN_VCR_OK_SENSE_PIN,
            .bms_ok_channel = VCRInterfaces::TEENSY_BMS_OK_SENSE_PIN,
            .imd_ok_channel = VCRInterfaces::TEENSY_IMD_OK_SENSE_PIN,
            .bspd_ok_channel = VCRInterfaces::TEENSY_BSPD_OK_SENSE_PIN,
            .coolant_mass_flowrate_channel = VCRInterfaces::TEENSY_COOLANT_MASS_FLOWRATE_PIN,
            .thermistor_3_channel = VCRInterfaces::TEENSY_THERMISTOR_3_PIN,
            .inv_coolant_1_channel = VCRInterfaces::ADC_CHANNEL_INV_COOLANT_1,
            .inv_coolant_2_channel = VCRInterfaces::ADC_CHANNEL_INV_COOLANT_2,
            .motor_coolant_1_channel = VCRInterfaces::ADC_CHANNEL_MOTOR_COOLANT_1,
            .motor_coolant_2_channel = VCRInterfaces::ADC_CHANNEL_MOTOR_COOLANT_2,
            .rl_load_cell_channel = VCRInterfaces::ADC_CHANNEL_RL_LOAD_CELL,
            .rl_sus_pot_channel = VCRInterfaces::ADC_CHANNEL_RL_SUS_POT,
            .rr_sus_pot_channel = VCRInterfaces::ADC_CHANNEL_RR_SUS_POT,
            .rr_load_cell_channel = VCRInterfaces::ADC_CHANNEL_RR_LOAD_CELL,
            .shdn_L_channel = VCRInterfaces::ADC_CHANNEL_SHDN_L,
            .shdn_K_channel = VCRInterfaces::ADC_CHANNEL_SHDN_K,
            .shdn_J_channel = VCRInterfaces::ADC_CHANNEL_SHDN_J,
            .shdn_I_channel = VCRInterfaces::ADC_CHANNEL_SHDN_I,
            .shdn_H_channel = VCRInterfaces::ADC_CHANNEL_SHDN_H,
            .thermistor_0_channel = VCRInterfaces::ADC_CHANNEL_THERMISTOR_0,
            .thermistor_1_channel = VCRInterfaces::ADC_CHANNEL_THERMISTOR_1,
            .thermistor_2_channel = VCRInterfaces::ADC_CHANNEL_THERMISTOR_2},
        ADCScales_s{
            .shdn_vcr_ok_scale = VCRInterfaces::TEENSY_SHDN_VCR_OK_SENSE_SCALE,
            .bms_ok_scale = VCRInterfaces::TEENSY_BMS_OK_SENSE_SCALE,
            .imd_ok_scale = VCRInterfaces::TEENSY_IMD_OK_SENSE_SCALE,
            .bspd_ok_scale = VCRInterfaces::TEENSY_BSPD_OK_SENSE_SCALE,
            .thermistor_3_scale = VCRInterfaces::TEENSY_THERMISTOR_3_SCALE,
            .inv_coolant_1_scale = VCRInterfaces::INV_COOLANT_SCALE,
            .inv_coolant_2_scale = VCRInterfaces::INV_COOLANT_SCALE,
            .motor_coolant_1_scale = VCRInterfaces::MOTOR_COOLANT_SCALE,
            .motor_coolant_2_scale = VCRInterfaces::MOTOR_COOLANT_SCALE,
            .rl_load_cell_scale = VCRInterfaces::RL_LOADCELL_SCALE,
            .rl_sus_pot_scale = VCRInterfaces::RL_SUS_POT_SCALE,
            .rr_sus_pot_scale = VCRInterfaces::RR_SUS_POT_SCALE,
            .rr_load_cell_scale = VCRInterfaces::RR_LOADCELL_SCALE,
            .shdn_L_scale = VCRInterfaces::SHDN_SCALE,
            .shdn_K_scale = VCRInterfaces::SHDN_SCALE,
            .shdn_J_scale = VCRInterfaces::SHDN_SCALE,
            .shdn_I_scale = VCRInterfaces::SHDN_SCALE,
            .shdn_H_scale = VCRInterfaces::SHDN_SCALE,
            .thermistor_0_scale = VCRInterfaces::THERMISTOR_SCALE,
            .thermistor_1_scale = VCRInterfaces::THERMISTOR_SCALE,
            .thermistor_2_scale = VCRInterfaces::THERMISTOR_SCALE,
            .thermistor_temp_scale = VCRInterfaces::COOLANT_TEMP_SCALE},
        ADCOffsets_s{
            .shdn_vcr_ok_offset = VCRInterfaces::TEENSY_SHDN_VCR_OK_SENSE_OFFSET,
            .bms_ok_offset = VCRInterfaces::TEENSY_BMS_OK_SENSE_OFFSET,
            .imd_ok_offset = VCRInterfaces::TEENSY_IMD_OK_SENSE_OFFSET,
            .bspd_ok_offset = VCRInterfaces::TEENSY_BSPD_OK_SENSE_OFFSET,
            .thermistor_3_offset = VCRInterfaces::TEENSY_THERMISTOR_3_OFFSET,
            .inv_coolant_1_offset = VCRInterfaces::INV_COOLANT_OFFSET,
            .inv_coolant_2_offset = VCRInterfaces::INV_COOLANT_OFFSET,
            .motor_coolant_1_offset = VCRInterfaces::MOTOR_COOLANT_OFFSET,
            .motor_coolant_2_offset = VCRInterfaces::MOTOR_COOLANT_OFFSET,
            .rl_load_cell_offset = VCRInterfaces::RL_LOADCELL_OFFSET,
            .rl_sus_pot_offset = VCRInterfaces::RL_SUS_POT_OFFSET,
            .rr_sus_pot_offset = VCRInterfaces::RR_SUS_POT_OFFSET,
            .rr_load_cell_offset = VCRInterfaces::RR_LOADCELL_OFFSET,
            .shdn_L_offset = VCRInterfaces::SHDN_OFFSET,
            .shdn_K_offset = VCRInterfaces::SHDN_OFFSET,
            .shdn_J_offset = VCRInterfaces::SHDN_OFFSET,
            .shdn_I_offset = VCRInterfaces::SHDN_OFFSET,
            .shdn_H_offset = VCRInterfaces::SHDN_OFFSET,
            .thermistor_0_offset = VCRInterfaces::THERMISTOR_OFFSET,
            .thermistor_1_offset = VCRInterfaces::THERMISTOR_OFFSET,
            .thermistor_2_offset = VCRInterfaces::THERMISTOR_OFFSET,
            .thermistor_temp_offset = VCRInterfaces::COOLANT_TEMP_OFFSET});
    ADCInterfaceInstance::instance().init();

    /* ---------- Flowmeter Interface ---------- */
    FlowmeterInterfaceInstance::create(VCRInterfaces::TEENSY_COOLANT_MASS_FLOWRATE_PIN);
    FlowmeterInterfaceInstance::instance().init();

    /* ---------- Ethernet Interface ---------- */
    VCREthernetInterfaceInstance::create();
    VCREthernetInterfaceInstance::instance().init_ethernet_device();

    /* ---------- Maintenance Panel ADC Interface ---------- */
    ADS112InterfaceInstance::create(Serial8, VCRInterfaces::MPB_ADC_SCALES, VCRInterfaces::MPB_ADC_OFFSETS);
    ADS112InterfaceInstance::instance().init();

    /* ---------- Drivebrain Interface ---------- */
    DrivebrainInterfaceInstance::create(
        EthernetIPDefsInstance::instance().drivebrain_ip,
        EthernetIPDefsInstance::instance().VCRData_port,
        VCREthernetInterfaceInstance::instance().get_vcr_data_send_socket());

    /* ---------- IO Expander Interface ---------- */
    Wire.begin();
    IOExpanderInterfaceInstance::create(
        Wire,
        IOExpanderParams_s{
            VCRInterfaces::IOEXPANDER_I2C_ADDRESS,
            IOExpanderPortMode_s{VCRInterfaces::PORTA_DIRECTIONS, VCRInterfaces::PORTA_PULLUPS, VCRInterfaces::PORTA_INVERTED},
            IOExpanderPortMode_s{VCRInterfaces::PORTB_DIRECTIONS, VCRInterfaces::PORTB_PULLUPS, VCRInterfaces::PORTB_INVERTED}});

    /* ---------- VCF Interface ---------- */
    VCFInterfaceInstance::create(sys_time::hal_millis(), VCRInterfaces::VCF_PEDALS_MAX_HEARTBEAT_MS);

    /* ---------- RSS Interface ---------- */
    RSSInterfaceInstance::create(VCRInterfaces::RSS_NODE_ID);

    /* ---------- TTPMS Interface ---------- */
    TTPMSInterfaceInstance::create();

    /* ---------- IR Temp Interface (rear brake rotors) ---------- */
    VCRIRTempInterfaceInstance::create();

    /* ---------- CAN Interfaces ---------- */
    CANInterfacesInstance::create(
        ACUInterfaceInstance::instance(),
        DrivebrainInterfaceInstance::instance(),
        fl_inverter_interface,
        fr_inverter_interface,
        rl_inverter_interface,
        rr_inverter_interface,
        VCFInterfaceInstance::instance(),
        RSSInterfaceInstance::instance(),
        TTPMSInterfaceInstance::instance(),
        VCRIRTempInterfaceInstance::instance());

    VCRCANInterfaceInstance::create(
        etl::delegate<void(CANInterfaces_s&, const CAN_message_t&, unsigned long, CANInterfaceType_e)>::create<VCRCANInterfaceImpl::vcr_recv_switch>());

    handle_CAN_setup(VCRCANInterfaceInstance::instance().INVERTER_CAN, VCRConstants::INVERTER_CAN_BAUDRATE, &VCRCANInterfaceImpl::on_inverter_can_receive);
    handle_CAN_setup(VCRCANInterfaceInstance::instance().TELEM_CAN, VCRConstants::TELEM_CAN_BAUDRATE, &VCRCANInterfaceImpl::on_telem_can_receive);
    handle_CAN_setup(VCRCANInterfaceInstance::instance().REAR_AUX_CAN, VCRConstants::RAUX_CAN_BAUDRATE, &VCRCANInterfaceImpl::on_auxillary_can_receive);
}

HT_TASK::TaskResponse run_read_adc_task(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    ADCInterfaceInstance::instance().tickADC(); // non-blocking: converts the last ADS7953 sweep, starts the next
    ADCInterfaceInstance::instance().updateFilteredValues(VCRInterfaces::LOADCELL_IIR_FILTER_ALPHA);
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse run_read_teensy_adc_task(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    ADCInterfaceInstance::instance().tickTeensy(); // blocking analogRead() of the Teensy-pin signals
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse run_read_mpb_adc_task(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    ADS112InterfaceInstance::instance().tick();
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse update_acu_heartbeat(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    ACUCANInterfaceData_s data = ACUInterfaceInstance::instance().get_latest_data(sys_time::hal_millis());
    digitalWrite(VCRInterfaces::SOFTWARE_OK_PIN, data.heartbeat_ok);
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse run_kick_watchdog(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    WatchdogInterfaceInstance::instance().update_watchdog_state(sys_time::hal_millis());
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse
read_ioexpander(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo) // TODO: make all of this in a separate IO Expander Interface
{
    IOExpanderInterfaceInstance::instance().read();

    // Inputs on Port A (0)
    vcr_data.interface_data.shutdown_sensing_data.bspd_is_ok = IOExpanderInterfaceInstance::instance().getBitPortA(0);
    // nothing = IOExpanderInterfaceInstance::instance().getBitPortA(1);
    // vcr_data.interface_data.shutdown_sensing_data.bspd_fault = IOExpanderInterfaceInstance::instance().getBitPortA(2);
    vcr_data.interface_data.ethernet_is_linked.vn_link = IOExpanderInterfaceInstance::instance().getBitPortA(3);
    vcr_data.interface_data.ethernet_is_linked.drivebrain_link = IOExpanderInterfaceInstance::instance().getBitPortA(4);
    vcr_data.interface_data.ethernet_is_linked.ubiquiti_link = IOExpanderInterfaceInstance::instance().getBitPortA(5);
    // vcr_data.interface_data.shutdown_sensing_data.bspd_missing = IOExpanderInterfaceInstance::instance().getBitPortA(6);
    // nothing = IOExpanderInterfaceInstance::instance().getBitPortA(7);

    // Inputs on Port B (1)
    // vcr_data.interface_data.shutdown_sensing_data.lv_present = IOExpanderInterfaceInstance::instance().getBitPortB(0);
    vcr_data.interface_data.shutdown_sensing_data.bms_is_ok = IOExpanderInterfaceInstance::instance().getBitPortB(1);
    vcr_data.interface_data.shutdown_sensing_data.imd_is_ok = IOExpanderInterfaceInstance::instance().getBitPortB(2);
    vcr_data.interface_data.shutdown_sensing_data.vcr_sw_is_ok = IOExpanderInterfaceInstance::instance().getBitPortB(3);
    vcr_data.interface_data.ethernet_is_linked.acu_link = IOExpanderInterfaceInstance::instance().getBitPortB(4);
    vcr_data.interface_data.ethernet_is_linked.teensy_link = IOExpanderInterfaceInstance::instance().getBitPortB(5);
    vcr_data.interface_data.ethernet_is_linked.vcf_link = IOExpanderInterfaceInstance::instance().getBitPortB(6);
    // nothing = IOExpanderInterfaceInstance::instance().getBitPortB(7);

    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse run_update_brakelight_task(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    digitalWrite(VCRInterfaces::BRAKELIGHT_CONTROL_PIN, VCFInterfaceInstance::instance().is_brake_pressed());
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse enable_motor_cooling(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    VehicleState_e vehicle_state = VehicleStateMachineInstance::instance().get_state(); // NOLINT will alway be populated so its ok
    bool enable_state = vehicle_state == VehicleState_e::READY_TO_DRIVE
                        || VCFInterfaceInstance::instance().get_latest_data().dash_input_state.dial_state == ControllerMode_e::MODE_2
                        || VCFInterfaceInstance::instance().get_latest_data().dash_input_state.dial_state == ControllerMode_e::MODE_3;
    digitalWrite(VCRInterfaces::MOTOR_COOLING_CONTROL_PIN, enable_state ? HIGH : LOW);
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse enable_inverter_cooling(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    VehicleState_e vehicle_state = VehicleStateMachineInstance::instance().get_state(); // NOLINT will alway be populated so its ok
    bool enable_state = vehicle_state == VehicleState_e::TRACTIVE_SYSTEM_ACTIVE
                        || vehicle_state == VehicleState_e::WANTING_READY_TO_DRIVE
                        || vehicle_state == VehicleState_e::READY_TO_DRIVE
                        || VCFInterfaceInstance::instance().get_latest_data().dash_input_state.dial_state == ControllerMode_e::MODE_2
                        || VCFInterfaceInstance::instance().get_latest_data().dash_input_state.dial_state == ControllerMode_e::MODE_5;
    digitalWrite(VCRInterfaces::INVERTER_COOLING_CONTROL_PIN, enable_state ? HIGH : LOW);

    return HT_TASK::TaskResponse::YIELD;
}

// adds rear suspension and vcr status CAN messages to the sent on next mega loop run
HT_TASK::TaskResponse enqueue_suspension_CAN_data(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    DrivebrainInterfaceInstance::instance().handle_enqueue_suspension_CAN_data(ADCInterfaceInstance::instance());
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse run_sample_flowmeter_task(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    FlowmeterInterfaceInstance::instance().tick(micros());
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse enqueue_flowmeter_CAN_data(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    FLOWMETER_DATA_t flowmeter_msg;
    // TODO: flow_rate is an unscaled int32 in HT_CAN, so this truncates to whole gpm (meter range is 0.53 - 9.2 gpm).
    //       Add a scale factor to the CAN signal (or send a smaller unit) to keep the decimals.
    flowmeter_msg.flow_rate = static_cast<int>(FlowmeterInterfaceInstance::instance().getFlowGPM());
    CAN_util::enqueue_msg(&flowmeter_msg, &Pack_FLOWMETER_DATA_ht_can, VCRCANInterfaceInstance::instance().telem_can_tx_buffer);
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse enqueue_controls_CAN_data(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    VCRControlsInstance::instance().send_controls_can_messages();
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse enqueue_coolant_temp_CAN_data(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    DrivebrainInterfaceInstance::instance().handle_enqueue_coolant_temp_CAN_data(ADCInterfaceInstance::instance());
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse enqueueFirmwareVersionCANData(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    VCR_FW_VERSION_t msg = FirmwareVersionCAN::makeFirmwareVersionMsg<VCR_FW_VERSION_t>();
    CAN_util::enqueue_msg(&msg, &Pack_VCR_FW_VERSION_ht_can, VCRCANInterfaceInstance::instance().telem_can_tx_buffer);
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse enqueue_inverter_CAN_data(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    fl_inverter_interface.send_INV_CONTROL_WORD();
    fl_inverter_interface.send_INV_SETPOINT_COMMAND();

    fr_inverter_interface.send_INV_CONTROL_WORD();
    fr_inverter_interface.send_INV_SETPOINT_COMMAND();

    rl_inverter_interface.send_INV_CONTROL_WORD();
    rl_inverter_interface.send_INV_SETPOINT_COMMAND();

    rr_inverter_interface.send_INV_CONTROL_WORD();
    rr_inverter_interface.send_INV_SETPOINT_COMMAND();

    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse enqueue_dashboard_CAN_data(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    VCFInterfaceInstance::instance().enqueue_vehicle_state_message(
        VehicleStateMachineInstance::instance().get_state(),
        DrivetrainInstance::instance().get_state(),
        VCRControlsInstance::instance().drivebrain_is_in_control());
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse handle_send_all_CAN_data(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    VCRCANInterfaceImpl::send_all_CAN_msgs(VCRCANInterfaceInstance::instance().inverter_can_tx_buffer, &VCRCANInterfaceInstance::instance().INVERTER_CAN);
    VCRCANInterfaceImpl::send_all_CAN_msgs(VCRCANInterfaceInstance::instance().telem_can_tx_buffer, &VCRCANInterfaceInstance::instance().TELEM_CAN);
    VCRCANInterfaceImpl::send_all_CAN_msgs(VCRCANInterfaceInstance::instance().rear_aux_can_tx_buffer, &VCRCANInterfaceInstance::instance().REAR_AUX_CAN);
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse handle_send_VCR_ethernet_data(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    DrivebrainInterfaceInstance::instance().handle_send_ethernet_data(
        VCREthernetInterfaceInstance::instance().make_vcr_data_msg(
            ADCInterfaceInstance::instance(),
            vcr_data.system_data.drivetrain_data,
            VCFInterfaceInstance::instance(),
            VehicleStateMachineInstance::instance(),
            DrivetrainInstance::instance(),
            fl_inverter_interface,
            fr_inverter_interface,
            rl_inverter_interface,
            rr_inverter_interface,
            VCRControlsInstance::instance(),
            ADS112InterfaceInstance::instance().get_channel(VCRInterfaces::LV_BAT_CURRENT_SENSOR_CHANNEL).conversion));
    return HT_TASK::TaskResponse::YIELD;
}

namespace async_tasks
{
    void handle_async_CAN_receive()
    {
        process_ring_buffer(
            VCRCANInterfaceInstance::instance().inverter_can_rx_buffer,
            CANInterfacesInstance::instance(),
            sys_time::hal_millis(),
            VCRCANInterfaceInstance::instance().can_recv_switch,
            CANInterfaceType_e::INVERTER);
        process_ring_buffer(
            VCRCANInterfaceInstance::instance().telem_can_rx_buffer,
            CANInterfacesInstance::instance(),
            sys_time::hal_millis(),
            VCRCANInterfaceInstance::instance().can_recv_switch,
            CANInterfaceType_e::TELEM);
        process_ring_buffer(
            VCRCANInterfaceInstance::instance().rear_aux_can_rx_buffer,
            CANInterfacesInstance::instance(),
            sys_time::hal_millis(),
            VCRCANInterfaceInstance::instance().can_recv_switch,
            CANInterfaceType_e::RAUX);
    }

    void handle_async_recvs()
    {
        // ethernet, etc...

        handle_async_CAN_receive();
    }

    VCRInterfaceData_s gather_latest_interface_data(CANInterfaces_s& can_interfaces)
    {
        VCRInterfaceData_s ret = vcr_data.interface_data;

        auto vcf_data = can_interfaces.vcf_interface.get_latest_data();
        auto acu_data = can_interfaces.acu_interface.get_latest_data(sys_time::hal_millis());
        auto drivebrain_telem_data = can_interfaces.db_interface.get_latest_telem_drivebrain_command();
        auto drivebrain_auxillary_data = can_interfaces.db_interface.get_latest_auxillary_drivebrain_command();

        auto fl_inv_mechanics = can_interfaces.fl_inverter_interface.get_motor_mechanics();
        auto fr_inv_mechanics = can_interfaces.fr_inverter_interface.get_motor_mechanics();
        auto rl_inv_mechanics = can_interfaces.rl_inverter_interface.get_motor_mechanics();
        auto rr_inv_mechanics = can_interfaces.rr_inverter_interface.get_motor_mechanics();

        auto fl_inv_status = can_interfaces.fl_inverter_interface.get_status();
        auto fr_inv_status = can_interfaces.fr_inverter_interface.get_status();
        auto rl_inv_status = can_interfaces.rl_inverter_interface.get_status();
        auto rr_inv_status = can_interfaces.rr_inverter_interface.get_status();

        ret.inverter_data.FL.speed_rpm = fl_inv_mechanics.actual_speed;
        ret.inverter_data.FR.speed_rpm = fr_inv_mechanics.actual_speed;
        ret.inverter_data.RL.speed_rpm = rl_inv_mechanics.actual_speed;
        ret.inverter_data.RR.speed_rpm = rr_inv_mechanics.actual_speed;

        ret.inverter_data.FL.dc_bus_voltage = fl_inv_status.dc_bus_voltage;
        ret.inverter_data.FR.dc_bus_voltage = fr_inv_status.dc_bus_voltage;
        ret.inverter_data.RL.dc_bus_voltage = rl_inv_status.dc_bus_voltage;
        ret.inverter_data.RR.dc_bus_voltage = rr_inv_status.dc_bus_voltage;

        ret.recvd_pedals_data = vcf_data.stamped_pedals;
        ret.recvd_steering_data = vcf_data.stamped_steering;
        ret.front_loadcell_data = vcf_data.front_loadcell_data;
        ret.rear_loadcell_data.RL_loadcell_analog = static_cast<uint32_t>(ADCInterfaceInstance::instance().getFilteredRLLoadCell());
        ret.rear_loadcell_data.RR_loadcell_analog = static_cast<uint32_t>(ADCInterfaceInstance::instance().getFilteredRRLoadCell());
        ret.rear_loadcell_data.valid_RL_sample = true;
        ret.rear_loadcell_data.valid_RR_sample = true;
        ret.front_suspot_data = vcf_data.front_suspot_data;
        ret.dash_input_state = vcf_data.dash_input_state;
        ret.latest_drivebrain_telem_command = drivebrain_telem_data;
        ret.latest_drivebrain_auxillary_command = drivebrain_auxillary_data;

        return ret;
    }

    HT_TASK::TaskResponse handle_async_main(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info)
    {
        handle_async_recvs();

        bool torque_mode_cycle_button_was_pressed = vcr_data.interface_data.dash_input_state.BUTTON_2;

        VCRInterfaceData_s new_interface_data = gather_latest_interface_data(CANInterfacesInstance::instance());

        vcr_data.system_data.drivetrain_data.measuredSpeeds = {
            new_interface_data.inverter_data.FL.speed_rpm,
            new_interface_data.inverter_data.FR.speed_rpm,
            new_interface_data.inverter_data.RL.speed_rpm,
            new_interface_data.inverter_data.RR.speed_rpm};

        vcr_data.system_data.drivetrain_data.measuredInverterFLPackVoltage = new_interface_data.inverter_data.FL.dc_bus_voltage;

        if (torque_mode_cycle_button_was_pressed && !new_interface_data.dash_input_state.BUTTON_2)
        {
            VCRControlsInstance::instance().cycle_torque_limit();
            VCFInterfaceInstance::instance().enqueue_torque_mode_LED_message(VCRControlsInstance::instance().get_current_torque_limit());
        }

        vcr_data.system_data.tc_mux_status = VCRControlsInstance::instance().get_tc_mux_status();
        vcr_data.system_data.vehicle_state_machine_state = VehicleStateMachineInstance::instance().tick_state_machine(sys_time::hal_millis());
        vcr_data.system_data.drivetrain_state_machine_state = DrivetrainInstance::instance().get_state();
        vcr_data.interface_data = new_interface_data;
        vcr_data.system_data.db_cntrl_status.drivebrain_is_in_control = VCRControlsInstance::instance().drivebrain_is_in_control();
        vcr_data.system_data.db_cntrl_status.drivebrain_controller_timing_failure = VCRControlsInstance::instance().drivebrain_timing_failure();

        return HT_TASK::TaskResponse::YIELD;
    }
} // namespace async_tasks

HT_TASK::TaskResponse debug_print(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    Serial.println("time\t:\taccel\t:\tbrake");
    Serial.print(vcr_data.interface_data.recvd_pedals_data.last_recv_millis);
    Serial.print("\t:\t");
    Serial.print(vcr_data.interface_data.recvd_pedals_data.pedals_data.accel_percent);
    Serial.print("\t:\t");
    Serial.print(vcr_data.interface_data.recvd_pedals_data.pedals_data.brake_percent);
    Serial.println();
    Serial.print("pedals heartbeat good: ");
    Serial.print(vcr_data.interface_data.recvd_pedals_data.heartbeat_ok);
    Serial.println();
    Serial.print("steering heartbeat good: ");
    Serial.print(vcr_data.interface_data.recvd_steering_data.heartbeat_ok);
    Serial.println();
    Serial.print("Pedals Brake Is Active: ");
    Serial.print(VCFInterfaceInstance::instance().is_brake_pressed() ? "YES" : "NO");
    Serial.println();
    Serial.print("Is Start Button Active: ");
    Serial.print(VCFInterfaceInstance::instance().is_start_button_pressed() ? "YES" : "NO");
    Serial.println();

    // Serial.println();
    // Serial.println();

    Serial.print("Drivetrain system state: ");
    Serial.println(static_cast<int>(DrivetrainInstance::instance().get_state()));
    Serial.print("Diagnostic FL #: ");
    Serial.print(DrivetrainInstance::instance().get_status().inverter_statuses.FL.diagnostic_number);
    Serial.print(" FR #: ");
    Serial.print(DrivetrainInstance::instance().get_status().inverter_statuses.FR.diagnostic_number);
    Serial.print(" RL #: ");
    Serial.print(DrivetrainInstance::instance().get_status().inverter_statuses.RL.diagnostic_number);
    Serial.print(" RR #: ");
    Serial.println(DrivetrainInstance::instance().get_status().inverter_statuses.RR.diagnostic_number);

    Serial.print("Vehicle state machine state: ");
    Serial.println(static_cast<int>(VehicleStateMachineInstance::instance().get_state()));
    Serial.println();
    Serial.print("launch controller state: ");
    Serial.println(static_cast<int>(VCRControlsInstance::instance().get_launch_controller().get_launch_state()));

    Serial.print("Start button pressed: ");
    Serial.println(vcr_data.interface_data.dash_input_state.start_btn_is_pressed);

    Serial.print("pedal recalibrate button pressed: ");
    Serial.println(vcr_data.interface_data.dash_input_state.preset_btn_is_pressed);

    Serial.print("mc reset button pressed: ");
    Serial.println(vcr_data.interface_data.dash_input_state.mc_reset_btn_is_pressed);

    // Serial.print("torque mode cycle button pressed: ");
    // Serial.println(vcr_data.interface_data.dash_input_state.);

    // Serial.println("IOExpander testing");
    // auto& s = vcr_data.interface_data.shutdown_sensing_data;
    // char buf[128]; //NOLINT is debug
    // snprintf(buf, sizeof(buf),
    //     "%-10s %-14s %-13s %-10s %-8s %-6s",
    //     "BSPD OK", "BSPD MISSING", "BSPD FAULTED", "VCR SW OK", "BMS OK", "IMD OK"
    // );
    // Serial.println(buf);

    // snprintf(buf, sizeof(buf),
    //     "%-10d %-14d %-13d %-10d %-8d %-6d",
    //     s.bspd_is_ok, s.bs, s.bspd_fault,
    //     s.watchdog_is_ok, s.bms_is_ok, s.imd_is_ok
    // );
    // Serial.println(buf);
    // Serial.println();

    // auto& e = vcr_data.interface_data.ethernet_is_linked;

    // snprintf(buf, sizeof(buf),
    //     "%-14s %-10s %-10s %-14s %-12s %-6s",
    //     "ACU LINK", "DB LINK", "VCF LINK", "TEENSY LINK", "DEBUG LINK", "UBIQUITI LINK"
    // );
    // Serial.println(buf);

    // snprintf(buf, sizeof(buf),
    //     "%-14d %-10d %-10d %-14d %-12d %-6d",
    //     e.acu_link, e.drivebrain_link, e.vcf_link,
    //     e.teensy_link, e.debug_link, e.ubiquiti_link
    // );
    // Serial.println(buf);
    // Serial.println();

    Serial.print("Load Cell RR: ");
    Serial.println(ADCInterfaceInstance::instance().getFilteredRRLoadCell());

    Serial.print("Load Cell RL: ");
    Serial.println(ADCInterfaceInstance::instance().getFilteredRLLoadCell());

    Serial.print("SusPot RR: ");
    Serial.println(ADCInterfaceInstance::instance().getRRSusPot().conversion);

    Serial.print("SusPot RL: ");
    Serial.println(ADCInterfaceInstance::instance().getRLSusPot().conversion);

    /* Maintenance Panel ADC (ADS112U04) */
    const AnalogConversion_s lv_bat_current = ADS112InterfaceInstance::instance().get_channel(VCRInterfaces::LV_BAT_CURRENT_SENSOR_CHANNEL);
    Serial.print("LV Battery Current (A): ");
    Serial.print(lv_bat_current.conversion);
    Serial.print("\traw: ");
    Serial.println(lv_bat_current.raw);

    // /* Drivebrain data */
    // Serial.print("Latest Drivebrain data: ");
    // Serial.print(vcr_data.interface_data.inverter_data.FL.commanded_torque);
    // Serial.print(" ");
    // Serial.print(vcr_data.interface_data.inverter_data.FR.commanded_torque);
    // Serial.print(" ");
    // Serial.print(vcr_data.interface_data.inverter_data.RL.commanded_torque);
    // Serial.print(" ");
    // Serial.println(vcr_data.interface_data.inverter_data.RR.commanded_torque);

    /* Drivetrain command sent to the inverters (zero unless the controller is commanding, e.g. READY_TO_DRIVE) */
    const auto& dt_command = VCRControlsInstance::instance()._debug_dt_command;
    Serial.println("Drivetrain Command:");
    Serial.println("\t\tFL\tFR\tRL\tRR");
    Serial.print("Speed (rpm)\t");
    Serial.print(dt_command.desired_speeds.FL);
    Serial.print("\t");
    Serial.print(dt_command.desired_speeds.FR);
    Serial.print("\t");
    Serial.print(dt_command.desired_speeds.RL);
    Serial.print("\t");
    Serial.println(dt_command.desired_speeds.RR);
    Serial.print("Torque Lim (Nm)\t");
    Serial.print(dt_command.torque_limits.FL);
    Serial.print("\t");
    Serial.print(dt_command.torque_limits.FR);
    Serial.print("\t");
    Serial.print(dt_command.torque_limits.RL);
    Serial.print("\t");
    Serial.println(dt_command.torque_limits.RR);
    Serial.println();

    Serial.print("Current Controller Mode: ");
    Serial.println(static_cast<uint8_t>(vcr_data.interface_data.dash_input_state.dial_state));

    /* Thermistor Data */
    // Serial.print("Thermistor 0 Analog: ");

    // Serial.println(ADCInterfaceInstance::instance().read_thermistor_0().conversion);
    // Serial.print(vcr_data.interface_data.thermistor_data.thermistor_0.thermistor_analog);
    // Serial.print(" Thermistor 0 degrees C: ");
    // Serial.println(vcr_data.interface_data.thermistor_data.thermistor_0.thermistor_degrees_C);
    // Serial.print("Thermistor 4 Analog: ");
    // Serial.print(vcr_data.interface_data.thermistor_data.thermistor_4.thermistor_analog);
    // Serial.print(" Thermistor 4 degrees C: ");
    // Serial.println(vcr_data.interface_data.thermistor_data.thermistor_4.thermistor_degrees_C);
    // Serial.print("Thermistor 5 Analog: ");
    // Serial.print(vcr_data.interface_data.thermistor_data.thermistor_5.thermistor_analog);
    // Serial.print(" Thermistor 5 degrees C: ");
    // Serial.println(vcr_data.interface_data.thermistor_data.thermistor_5.thermistor_degrees_C);
    // Serial.print("Thermistor 6 Analog: ");
    // Serial.print(vcr_data.interface_data.thermistor_data.thermistor_6.thermistor_analog);
    // Serial.print(" Thermistor 6 degrees C: ");
    // Serial.println(vcr_data.interface_data.thermistor_data.thermistor_6.thermistor_degrees_C);
    // Serial.print("Thermistor 7 Analog: ");
    // Serial.print(vcr_data.interface_data.thermistor_data.thermistor_7.thermistor_analog);
    // Serial.print(" Thermistor 7 degrees C: ");
    // Serial.println(vcr_data.interface_data.thermistor_data.thermistor_7.thermistor_degrees_C);

    /* TTPMS Data */
    const TTPMSAllSensorData_s all_ttpms_data = TTPMSInterfaceInstance::instance().getTTPMSData();
    const char* names[ttpms_default_params::NUM_SENSORS] = {"FL", "FR", "RL", "RR"};
    const TTPMSSingleSensorData_s* sensors[ttpms_default_params::NUM_SENSORS] =
        {&all_ttpms_data.fl_ttpms, &all_ttpms_data.fr_ttpms, &all_ttpms_data.rl_ttpms, &all_ttpms_data.rr_ttpms};
    const unsigned long now = millis();

    Serial.print("\n=========================== TTPMS @ ");
    Serial.print(now / 1000.0f, 1);
    Serial.println(" s ===========================");
    Serial.println("Corner\tBase ID\tStatus\tAge\tSN\tNode\tBatt\tGauge\tHS_P\tRSSI\tSensT\tFlags");

    for (size_t i = 0; i < ttpms_default_params::NUM_SENSORS; i++)
    {
        const TTPMSSingleSensorData_s& sensor = *sensors[i];
        const unsigned long last_recv = max(sensor.last_pressure_recv_millis, max(sensor.last_temp_recv_millis, sensor.last_status_recv_millis));
        const char* status = (last_recv == 0) ? "NONE" : (sensor.serial_number == 0) ? "RX ONLY" : "LIVE";
        Serial.print(names[i]);
        Serial.print("\t0x");
        Serial.print(TTPMSInterfaceInstance::instance().getSensorBaseCANID(static_cast<TTPMSCorner_e>(i)), HEX);
        Serial.print("\t");
        Serial.print(status);
        if (last_recv == 0)
        {
            Serial.println();
            continue;
        }
        Serial.print("\t");
        Serial.print((now - last_recv) / 1000.0f, 1);
        Serial.print("\t");
        Serial.print(sensor.serial_number);
        Serial.print("\t");
        Serial.print(sensor.node_id);
        Serial.print("\t");
        Serial.print(sensor.battery_voltage_mv);
        Serial.print("\t");
        Serial.print(sensor.gauge_pressure_psi, 2);
        Serial.print("\t");
        Serial.print(sensor.pressure_psi, 3);
        Serial.print("\t");
        Serial.print(sensor.rssi_dbm);
        Serial.print("\t");
        Serial.print(sensor.sensor_temp, 1);
        Serial.print("\t");
        if (sensor.is_battery_low)
        {
            Serial.print("LOW_BATT ");
        }
        if (sensor.is_rssi_weak)
        {
            Serial.print("WEAK_RSSI");
        }
        Serial.println();
    }

    bool any_temps = false;
    for (size_t i = 0; i < ttpms_default_params::NUM_SENSORS; i++)
    {
        const TTPMSSingleSensorData_s& sensor = *sensors[i];
        if (sensor.last_temp_recv_millis == 0)
        {
            continue;
        }
        if (!any_temps)
        {
            Serial.println("IR temps (C), CH1 inside -> CH16 outside:");
            Serial.print("Corner");
            for (size_t channel = 0; channel < ttpms_default_params::TEMP_CHANNELS; channel++)
            {
                Serial.print("\tCH");
                Serial.print(channel + 1);
            }
            Serial.println();
            any_temps = true;
        }
        Serial.print(names[i]);
        for (size_t channel = 0; channel < ttpms_default_params::TEMP_CHANNELS; channel++)
        {
            Serial.print("\t");
            Serial.print(sensor.temp_data[channel], 1);
        }
        Serial.println();
    }
    Serial.println("Units: Age s | Batt mV | Gauge, HS_P psi | RSSI dBm | SensT C");
    Serial.println("NONE = receiver not heard | RX ONLY = receiver on bus, no sensor data | LIVE = sensor reporting");

    /* IR Temp Data (rear brake rotors) */
    const IRTempAllSensorData_s ir_temp_data = VCRIRTempInterfaceInstance::instance().getIRTempData();
    const char* ir_names[ir_temp_default_params::NUM_SENSORS] = {"RL", "RR"};
    const IRTempSingleSensorData_s* ir_sensors[ir_temp_default_params::NUM_SENSORS] = {&ir_temp_data.left_sensor, &ir_temp_data.right_sensor};

    Serial.println("\nIR Temps (C):");
    Serial.print("Corner\tBase ID\tAge\tMax\tAvg");
    for (size_t channel = 0; channel < ir_temp_default_params::TEMP_CHANNELS; channel++)
    {
        Serial.print("\tCH");
        Serial.print(channel + 1);
    }
    Serial.println();

    for (size_t i = 0; i < ir_temp_default_params::NUM_SENSORS; i++)
    {
        const IRTempSingleSensorData_s& sensor = *ir_sensors[i];
        Serial.print(ir_names[i]);
        Serial.print("\t0x");
        Serial.print(VCRIRTempInterfaceInstance::instance().getSensorBaseCANID(static_cast<IRTempSensor_e>(i)), HEX);
        if (sensor.last_recv_millis == 0)
        {
            Serial.println("\tNONE");
            continue;
        }
        Serial.print("\t");
        Serial.print((now - sensor.last_recv_millis) / 1000.0f, 1);
        Serial.print("\t");
        Serial.print(sensor.max_temp, 1);
        Serial.print("\t");
        Serial.print(sensor.avg_temp, 1);
        for (size_t channel = 0; channel < ir_temp_default_params::TEMP_CHANNELS; channel++)
        {
            Serial.print("\t");
            Serial.print(sensor.temp_data[channel], 1);
        }
        Serial.println();
    }
    for (size_t i = 0; i < ir_temp_default_params::NUM_SENSORS; i++)
    {
        const IRTempSingleSensorData_s& sensor = *ir_sensors[i];
        if (sensor.brake_internal_sensor_temp_last_recv_millis != 0)
        {
            Serial.print(ir_names[i]);
            Serial.print(" sensor package temp (C, keep < 85): ");
            Serial.print(sensor.brake_internal_sensor_temp, 1);
            Serial.print("\tage s: ");
            Serial.println((now - sensor.brake_internal_sensor_temp_last_recv_millis) / 1000.0f, 1);
        }
    }
    Serial.println("Age s | NONE = sensor not heard");

    Serial.println();

    return HT_TASK::TaskResponse::YIELD;
}
