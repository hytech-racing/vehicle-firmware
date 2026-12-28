#include "VCF_InterfaceTasks.hpp"

#include <algorithm>

void initializeAllInterfaces()
{
    SPI.begin();
    Serial.begin(VCFInterfaces::SERIAL_BAUDRATE); // NOLINT
    Wire2.begin();

    /* Watchdog Interface */
    WatchdogInterfaceInstance::create(WatchdogPinout_s{VCFInterfaces::WATCHDOG_KICK_PIN, VCFInterfaces::SOFTWARE_OK_PIN});
    WatchdogInterfaceInstance::instance().init();

    /* ACU Interface */
    ACUInterfaceInstance::create();

    /* ADC Interface */
    ADCInterfaceInstance::create(
        ADCPinout_s{
            .spi_cs_pin = VCFInterfaces::ADC_CS,
            .spi_miso_pin = VCFInterfaces::ADC_MISO,
            .spi_mosi_pin = VCFInterfaces::ADC_MOSI,
            .spi_sck_pin = VCFInterfaces::ADC_SCK,
            .spi_speed = VCFInterfaces::ADC_SPI_SPEED},
        ADCChannels_s{
            .shdn_E_channel = VCFInterfaces::TEENSY_SHDN_E_PIN,
            .fl_suspot_channel = VCFInterfaces::TEENSY_FL_SUSPOT_PIN,
            .fr_suspot_channel = VCFInterfaces::TEENSY_FR_SUSPOT_PIN,
            .ebs_pressure_1_channel = VCFInterfaces::TEENSY_EBS_PRESSURE_1_PIN,
            .ebs_pressure_2_channel = VCFInterfaces::TEENSY_EBS_PRESSURE_2_PIN,
            .fl_brake_pressure_channel = VCFInterfaces::TEENSY_FL_BRAKE_PRESSURE_PIN,
            .fr_brake_pressure_channel = VCFInterfaces::TEENSY_FR_BRAKE_PRESSURE_PIN,
            .analog_steering_1_channel = VCFInterfaces::TEENSY_ANALOG_STEERING_1_PIN,
            .analog_steering_2_channel = VCFInterfaces::TEENSY_ANALOG_STEERING_2_PIN,
            .accel_1_channel = VCFInterfaces::TEENSY_ACCEL_1_PIN,
            .accel_2_channel = VCFInterfaces::TEENSY_ACCEL_2_PIN,
            .brake_load_cell_channel = VCFInterfaces::TEENSY_BRAKE_LOAD_CELL_PIN,
            .brake_high_channel = VCFInterfaces::TEENSY_BRAKE_HIGH_PIN,
            .shdn_A_channel = VCFInterfaces::ADC_CHANNEL_SHDN_A,
            .shdn_B_channel = VCFInterfaces::ADC_CHANNEL_SHDN_B,
            .shdn_D_channel = VCFInterfaces::ADC_CHANNEL_SHDN_D,
            .shdn_F_channel = VCFInterfaces::ADC_CHANNEL_SHDN_F,
            .shdn_G_channel = VCFInterfaces::ADC_CHANNEL_SHDN_G,
            .shdn_H_channel = VCFInterfaces::ADC_CHANNEL_SHDN_H,
            .strain_gauge_1_channel = VCFInterfaces::ADC_CHANNEL_STRAIN_GAUGE_1,
            .strain_gauge_2_channel = VCFInterfaces::ADC_CHANNEL_STRAIN_GAUGE_2,
            .strain_gauge_3_channel = VCFInterfaces::ADC_CHANNEL_STRAIN_GAUGE_3,
            .strain_gauge_4_channel = VCFInterfaces::ADC_CHANNEL_STRAIN_GAUGE_4,
            .strain_gauge_5_channel = VCFInterfaces::ADC_CHANNEL_STRAIN_GAUGE_5,
            .fl_load_cell_channel = VCFInterfaces::ADC_CHANNEL_FL_LOAD_CELL,
            .fr_load_cell_channel = VCFInterfaces::ADC_CHANNEL_FR_LOAD_CELL,
            .track_dist_1_channel = VCFInterfaces::ADC_CHANNEL_TRACK_DIST_1,
            .track_dist_2_channel = VCFInterfaces::ADC_CHANNEL_TRACK_DIST_2,
            .track_temp_channel = VCFInterfaces::ADC_CHANNEL_TRACK_TEMP},
        ADCScales_s{
            .shdn_E_scale = VCFInterfaces::TEENSY_SHDN_E_SCALE,
            .fl_suspot_scale = VCFInterfaces::TEENSY_FL_SUSPOT_SCALE,
            .fr_suspot_scale = VCFInterfaces::TEENSY_FR_SUSPOT_SCALE,
            .ebs_pressure_1_scale = VCFInterfaces::TEENSY_EBS_PRESSURE_1_SCALE,
            .ebs_pressure_2_scale = VCFInterfaces::TEENSY_EBS_PRESSURE_2_SCALE,
            .fl_brake_pressure_scale = VCFInterfaces::TEENSY_FL_BRAKE_PRESSURE_SCALE,
            .fr_brake_pressure_scale = VCFInterfaces::TEENSY_FR_BRAKE_PRESSURE_SCALE,
            .analog_steering_1_scale = VCFInterfaces::TEENSY_ANALOG_STEERING_1_SCALE,
            .analog_steering_2_scale = VCFInterfaces::TEENSY_ANALOG_STEERING_2_SCALE,
            .accel_1_scale = VCFInterfaces::TEENSY_ACCEL_1_SCALE,
            .accel_2_scale = VCFInterfaces::TEENSY_ACCEL_2_SCALE,
            .brake_load_cell_scale = VCFInterfaces::TEENSY_BRAKE_LOAD_CELL_SCALE,
            .shdn_A_scale = VCFInterfaces::SHDN_SCALE,
            .shdn_B_scale = VCFInterfaces::SHDN_SCALE,
            .shdn_D_scale = VCFInterfaces::SHDN_SCALE,
            .shdn_F_scale = VCFInterfaces::SHDN_SCALE,
            .shdn_G_scale = VCFInterfaces::SHDN_SCALE,
            .shdn_H_scale = VCFInterfaces::SHDN_SCALE,
            .strain_gauge_1_scale = VCFInterfaces::STRAIN_GAUGE_SCALE,
            .strain_gauge_2_scale = VCFInterfaces::STRAIN_GAUGE_SCALE,
            .strain_gauge_3_scale = VCFInterfaces::STRAIN_GAUGE_SCALE,
            .strain_gauge_4_scale = VCFInterfaces::STRAIN_GAUGE_SCALE,
            .strain_gauge_5_scale = VCFInterfaces::STRAIN_GAUGE_SCALE,
            .fl_load_cell_scale = VCFInterfaces::FL_LOADCELL_SCALE,
            .fr_load_cell_scale = VCFInterfaces::FR_LOADCELL_SCALE,
            .track_dist_1_scale = VCFInterfaces::TRACK_DIST_SCALE,
            .track_dist_2_scale = VCFInterfaces::TRACK_DIST_SCALE,
            .track_temp_scale = VCFInterfaces::TRACK_TEMP_SCALE},
        ADCOffsets_s{
            .shdn_E_offset = VCFInterfaces::TEENSY_SHDN_E_OFFSET,
            .fl_suspot_offset = VCFInterfaces::TEENSY_FL_SUSPOT_OFFSET,
            .fr_suspot_offset = VCFInterfaces::TEENSY_FR_SUSPOT_OFFSET,
            .ebs_pressure_1_offset = VCFInterfaces::TEENSY_EBS_PRESSURE_1_OFFSET,
            .ebs_pressure_2_offset = VCFInterfaces::TEENSY_EBS_PRESSURE_2_OFFSET,
            .fl_brake_pressure_offset = VCFInterfaces::TEENSY_FL_BRAKE_PRESSURE_OFFSET,
            .fr_brake_pressure_offset = VCFInterfaces::TEENSY_FR_BRAKE_PRESSURE_OFFSET,
            .analog_steering_1_offset = VCFInterfaces::TEENSY_ANALOG_STEERING_1_OFFSET,
            .analog_steering_2_offset = VCFInterfaces::TEENSY_ANALOG_STEERING_2_OFFSET,
            .accel_1_offset = VCFInterfaces::TEENSY_ACCEL_1_OFFSET,
            .accel_2_offset = VCFInterfaces::TEENSY_ACCEL_2_OFFSET,
            .brake_load_cell_offset = VCFInterfaces::TEENSY_BRAKE_LOAD_CELL_OFFSET,
            .shdn_A_offset = VCFInterfaces::SHDN_OFFSET,
            .shdn_B_offset = VCFInterfaces::SHDN_OFFSET,
            .shdn_D_offset = VCFInterfaces::SHDN_OFFSET,
            .shdn_F_offset = VCFInterfaces::SHDN_OFFSET,
            .shdn_G_offset = VCFInterfaces::SHDN_OFFSET,
            .shdn_H_offset = VCFInterfaces::SHDN_OFFSET,
            .strain_gauge_1_offset = VCFInterfaces::STRAIN_GAUGE_OFFSET,
            .strain_gauge_2_offset = VCFInterfaces::STRAIN_GAUGE_OFFSET,
            .strain_gauge_3_offset = VCFInterfaces::STRAIN_GAUGE_OFFSET,
            .strain_gauge_4_offset = VCFInterfaces::STRAIN_GAUGE_OFFSET,
            .strain_gauge_5_offset = VCFInterfaces::STRAIN_GAUGE_OFFSET,
            .fl_load_cell_offset = VCFInterfaces::FL_LOADCELL_OFFSET,
            .fr_load_cell_offset = VCFInterfaces::FR_LOADCELL_OFFSET,
            .track_dist_1_offset = VCFInterfaces::TRACK_DIST_OFFSET,
            .track_dist_2_offset = VCFInterfaces::TRACK_DIST_OFFSET,
            .track_temp_offset = VCFInterfaces::TRACK_TEMP_OFFSET});

    ADCInterfaceInstance::instance().init();

    /* IR Temp Interface */
    VCFIRTempInterfaceInstance::create();

    /* Dashboard Interface */
    DashboardGPIOs_s dashboard_gpios = {
        .BRIGHTNESS_CONTROL_PIN = VCFInterfaces::BRIGHTNESS_CONTROL_PIN,
        .PRESET_BUTTON = VCFInterfaces::BTN_PRESET_READ,
        .MC_CYCLE_BUTTON = VCFInterfaces::BTN_MC_CYCLE_READ,
        .START_BUTTON = VCFInterfaces::BTN_START_READ,
        .DATA_BUTTON = VCFInterfaces::BTN_DATA_READ,
        .BUTTON_2 = VCFInterfaces::BUTTON_2};
    DashboardInterfaceInstance::create(dashboard_gpios, VCFSystems::IO_EXPANDER_ADDR, Wire2); // NOLINT
    DashboardInterfaceInstance::instance().init();

    /* Neopixel Interface */
    NeopixelInterfaceInstance::create(VCFSystems::NEOPIXEL_COUNT, VCFInterfaces::NEOPIXEL_CONTROL_PIN);
    NeopixelInterfaceInstance::instance().init();

    /* Orbis Interface */
    OrbisInterfaceInstance::create(&Serial2);

    /* VCR Interface */
    VCRInterfaceInstance::create();

    /* CAN Interfaces */
    CANInterfacesInstance::create(
        ACUInterfaceInstance::instance(),
        VCFIRTempInterfaceInstance::instance(),
        DashboardInterfaceInstance::instance(),
        VCRInterfaceInstance::instance());

    VCFCANInterfaceInstance::create(
        etl::delegate<void(CANInterfaces_s&, const CAN_message_t&, unsigned long, CANInterfaceType_e)>::create<VCFCANInterfaceImpl::vcf_recv_switch>());

    // TELEM (CAN FD) MUST be set up before the classic buses: the FD setBaudRate() sets the CAN clock for every controller.
    CANFD_timings_t telem_timings;
    telem_timings.clock = CLK_80MHz;
    telem_timings.baudrate = VCFConstants::TELEM_CAN_BAUDRATE;
    telem_timings.baudrateFD = VCFConstants::TELEM_CAN_FD_DATA_BAUDRATE;
    telem_timings.propdelay = VCFConstants::TELEM_CAN_FD_PROPDELAY_NS;
    telem_timings.bus_length = VCFConstants::TELEM_CAN_FD_BUS_LENGTH_M;
    telem_timings.sample = VCFConstants::TELEM_CAN_FD_SAMPLE_POINT_PERCENT;
    if (!handle_CANFD_setup(VCFCANInterfaceInstance::instance().TELEM_CAN, telem_timings, &VCFCANInterfaceImpl::on_telem_can_recv))
    {
        Serial.println("TELEM CAN FD setup failed: no valid bit timing for the selected clock");
    }
    handle_CAN_setup(VCFCANInterfaceInstance::instance().FRONT_AUX_CAN, VCFConstants::FAUX_CAN_BAUDRATE, &VCFCANInterfaceImpl::on_front_aux_can_recv);

    /* Ethernet */
    VCFEthernetInterfaceInstance::create();
    VCFEthernetInterfaceInstance::instance().initEthernetDevice();
}

HT_TASK::TaskResponse readADCTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    // Converts the last ADS7953 sweep and starts the next one (all 16 channels, non-blocking).
    ADCInterfaceInstance::instance().tickADC();
    // Reads the Teensy-pin signals (blocking analogRead()s; the ADS7953 sweep runs in the background meanwhile).
    ADCInterfaceInstance::instance().tickTeensy();
    ADCInterfaceInstance::instance().updateFilteredValues(VCFInterfaces::LOADCELL_IIR_FILTER_ALPHA);
    OrbisInterfaceInstance::instance().sample();
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse kickWatchdogTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    WatchdogInterfaceInstance::instance().updateWatchdogState(sys_time::hal_millis());
    return HT_TASK::TaskResponse::YIELD;
}

// bool init_read_gpio_task()
// {
//     // Setting digital/analog buttons D10-D6, A8 as inputs
//     pinMode(BTN_DIM_READ, INPUT);
//     pinMode(BTN_PRESET_READ, INPUT);
//     pinMode(BTN_MC_CYCLE_READ, INPUT);
//     pinMode(BTN_MODE_READ, INPUT);
//     pinMode(BTN_START_READ, INPUT);
//     pinMode(BTN_DATA_READ, INPUT);

//     return HT_TASK::TaskResponse::YIELD;
// }
// bool run_read_gpio_task()
// {
//     // Doing digital read on all digital inputs
//     int dimButton = digitalRead(BTN_DIM_READ);
//     int presetButton = digitalRead(BTN_PRESET_READ);
//     int mcCycleButton = digitalRead(BTN_MC_CYCLE_READ);
//     int modeButton = digitalRead(BTN_MODE_READ);
//     int startButton = digitalRead(BTN_START_READ);
//     int dataButton = digitalRead(BTN_DATA_READ);

//     vcf_data.interface_data.dash_input_state.dim_btn_is_pressed = dimButton;
//     vcf_data.interface_data.dash_input_state.preset_btn_is_pressed = presetButton;
//     vcf_data.interface_data.dash_input_state.mc_reset_btn_is_pressed = mcCycleButton;
//     vcf_data.interface_data.dash_input_state.mode_btn_is_pressed = modeButton;
//     vcf_data.interface_data.dash_input_state.start_btn_is_pressed = startButton;
//     vcf_data.interface_data.dash_input_state.data_btn_is_pressed = dataButton;

//     return HT_TASK::TaskResponse::YIELD;
// }

HT_TASK::TaskResponse enqueueVCFDataTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    VCF_DATA_t msg_out = {};
    ADCInterface& adc = ADCInterfaceInstance::instance();

    /* PedalsSystemData_s */
    const PedalsSystemData_s& pedals_data = PedalsSystemInstance::instance().getPedalsSystemData();
    msg_out.accel_implausible = pedals_data.is_accel_pedal_implausible;
    msg_out.brake_implausible = pedals_data.brake_is_implausible;
    msg_out.brake_accel_implausibility = pedals_data.brake_and_accel_pressed_implausibility_high;
    msg_out.accel_pedal_active = pedals_data.is_accel_pressed;
    msg_out.brake_pedal_active = pedals_data.is_brake_pressed;
    msg_out.mechanical_brake_active = pedals_data.is_mech_brake_active;
    msg_out.implaus_exceeded_max_duration = pedals_data.implausibility_has_exceeded_max_duration;
    msg_out.accel_pedal_ro = HT_CAN_accel_pedal_ro_toS(pedals_data.accel_percent);
    msg_out.brake_pedal_ro = HT_CAN_brake_pedal_ro_toS(pedals_data.brake_percent);

    /* Brake load cell + brake high (raw pedal sensor inputs) */
    msg_out.brake_load_cell_raw = static_cast<uint16_t>(adc.getBrakeLoadCell().raw);
    msg_out.brake_high = adc.isBrakeHigh();

    /* SteeringSystemData_s */
    const SteeringSystemData_s steering_data = SteeringSystemInstance::instance().getSteeringSystemData();
    msg_out.steering_analog_oor = steering_data.analog_oor_implausibility;
    msg_out.steering_both_sensors_fail = steering_data.both_sensors_fail;
    msg_out.steering_digital_oor = steering_data.digital_oor_implausibility;
    msg_out.steering_dtheta_exceeded_analog = steering_data.dtheta_exceeded_analog;
    msg_out.steering_dtheta_exceeded_digital = steering_data.dtheta_exceeded_digital;
    msg_out.steering_interface_sensor_error = steering_data.interface_sensor_error;
    msg_out.steering_output_steering_angle_ro = HT_CAN_steering_output_steering_angle_ro_toS(steering_data.output_steering_angle);
    msg_out.steering_sensor_disagreement = steering_data.sensor_disagreement_implausibility;
    msg_out.steering_analog_raw = steering_data.analog_raw;
    msg_out.steering_digital_raw = steering_data.digital_raw;

    /* FrontLoadCellData_s + FrontSusPotData_s */
    msg_out.fl_load_cell = static_cast<uint16_t>(adc.getFilteredFLLoadCell());
    msg_out.fr_load_cell = static_cast<uint16_t>(adc.getFilteredFRLoadCell());
    // TODO: sus pots (pins 38/39) need a calibration to mm before they can be sent. Raw counts would overflow the 0.01 mm encoding.
    msg_out.fl_shock_pot_ro = 0;
    msg_out.fr_shock_pot_ro = 0;

    /* Front strain gauges (raw ADC counts until calibrated) */
    msg_out.front_strain_gauge_1 = static_cast<uint16_t>(adc.getStrainGauge1().raw);
    msg_out.front_strain_gauge_2 = static_cast<uint16_t>(adc.getStrainGauge2().raw);
    msg_out.front_strain_gauge_3 = static_cast<uint16_t>(adc.getStrainGauge3().raw);
    msg_out.front_strain_gauge_4 = static_cast<uint16_t>(adc.getStrainGauge4().raw);
    msg_out.front_strain_gauge_5 = static_cast<uint16_t>(adc.getStrainGauge5().raw);

    /* Track sensors (raw ADC counts until calibrated) */
    msg_out.track_dist_1 = static_cast<uint16_t>(adc.getTrackDist1().raw);
    msg_out.track_dist_2 = static_cast<uint16_t>(adc.getTrackDist2().raw);
    msg_out.track_temp = static_cast<uint16_t>(adc.getTrackTemp().raw);

    /* EBS air pressures (EBS status is owned by RDC) */
    msg_out.ebs_air_pressure_1 = static_cast<uint8_t>(
        std::clamp(adc.getEBSPressure1().conversion, VCFInterfaces::EBS_PRESSURE_MIN_PSI, VCFInterfaces::EBS_PRESSURE_MAX_PSI));
    msg_out.ebs_air_pressure_2 = static_cast<uint8_t>(
        std::clamp(adc.getEBSPressure2().conversion, VCFInterfaces::EBS_PRESSURE_MIN_PSI, VCFInterfaces::EBS_PRESSURE_MAX_PSI));

    /* BrakeFluidPressureData_s (raw counts: RDC converts to psi itself) */
    msg_out.fl_brake_pressure = static_cast<uint16_t>(adc.getFLBrakePressure().raw);
    msg_out.fr_brake_pressure = static_cast<uint16_t>(adc.getFRBrakePressure().raw);

    /* DashInputState_s */
    const DashInputState_s dash_outputs = DashboardInterfaceInstance::instance().getDashboardOutputs();
    msg_out.dim_button = dash_outputs.btn_dim_read_is_pressed;
    msg_out.preset_button = dash_outputs.preset_btn_is_pressed;
    msg_out.mode_button = 0; // no mode button on the dash
    msg_out.motor_controller_cycle_button = dash_outputs.mc_reset_btn_is_pressed;
    msg_out.start_button = dash_outputs.start_btn_is_pressed;
    msg_out.data_button_is_pressed = dash_outputs.data_btn_is_pressed;
    msg_out.left_shifter_button = 0;
    msg_out.right_shifter_button = dash_outputs.BUTTON_2;
    msg_out.led_dimmer_button = dash_outputs.brightness_ctrl_btn_is_pressed;
    msg_out.dash_dial_mode = static_cast<uint8_t>(dash_outputs.dial_state);

    /* Shutdown voltages */
    msg_out.shdn_a_voltage_ro = HT_CAN_shdn_a_voltage_ro_toS(adc.getShdnA().conversion);
    msg_out.shdn_b_voltage_ro = HT_CAN_shdn_b_voltage_ro_toS(adc.getShdnB().conversion);
    msg_out.shdn_d_voltage_ro = HT_CAN_shdn_d_voltage_ro_toS(adc.getShdnD().conversion);
    msg_out.shdn_e_voltage_ro = HT_CAN_shdn_e_voltage_ro_toS(adc.getShdnE().conversion);
    msg_out.shdn_f_voltage_ro = HT_CAN_shdn_f_voltage_ro_toS(adc.getShdnF().conversion);
    msg_out.shdn_g_voltage_ro = HT_CAN_shdn_g_voltage_ro_toS(adc.getShdnG().conversion);
    msg_out.shdn_h_voltage_ro = HT_CAN_shdn_h_voltage_ro_toS(adc.getShdnH().conversion);

    /* FWVersionInfo */
    const VCF_FW_VERSION_t fw_version = FirmwareVersionCAN::makeFirmwareVersionMsg<VCF_FW_VERSION_t>();
    msg_out.fw_git_hash = fw_version.fw_git_hash;
    msg_out.fw_on_main_or_master = fw_version.fw_on_main_or_master;

    CAN_util::enqueue_fd_msg(&msg_out, &Pack_VCF_DATA_ht_can, VCFCANInterfaceInstance::instance().telem_can_tx_buffer);
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse clearCANBuffersTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    VCFCANInterfaceImpl::send_all_CAN_msgs(VCFCANInterfaceInstance::instance().telem_can_tx_buffer, &VCFCANInterfaceInstance::instance().TELEM_CAN);
    VCFCANInterfaceImpl::send_all_CAN_msgs(VCFCANInterfaceInstance::instance().front_aux_can_tx_buffer, &VCFCANInterfaceInstance::instance().FRONT_AUX_CAN);

    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse sampleCANTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    process_ring_buffer_FD(
        VCFCANInterfaceInstance::instance().telem_can_rx_buffer,
        CANInterfacesInstance::instance(),
        sys_time::hal_millis(),
        etl::delegate<void(CANInterfaces_s&, const CANFD_message_t&, unsigned long, CANInterfaceType_e)>::create<VCFCANInterfaceImpl::vcf_telem_recv_switch>(),
        CANInterfaceType_e::TELEM);
    process_ring_buffer(
        VCFCANInterfaceInstance::instance().front_aux_can_rx_buffer,
        CANInterfacesInstance::instance(),
        sys_time::hal_millis(),
        VCFCANInterfaceInstance::instance().can_recv_switch,
        CANInterfaceType_e::FAUX);

    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse initSendAllETHDataTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    VCFEthernetInterfaceInstance::instance().initEthernetDevice();
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse sendAllETHDataTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    hytech_msgs_VCFData_s msg = VCFEthernetInterfaceInstance::instance().make_vcf_data_msg(
        ADCInterfaceInstance::instance(),
        DashboardInterfaceInstance::instance(),
        PedalsSystemInstance::instance(),
        SteeringSystemInstance::instance(),
        VCFIRTempInterfaceInstance::instance());
    VCFEthernetInterfaceInstance::instance().handleSendVCFETHData(msg);
    return HT_TASK::TaskResponse::YIELD;
}

// HT_TASK::TaskResponse init_handle_receive_vcr_ethernet_data() {
//     VCFEthernetInterface::VCF_socket.begin(EthernetIPDefsInstance::instance().VCFData_port);

//     return HT_TASK::TaskResponse::YIELD;
// }

// HT_TASK::TaskResponse run_handle_receive_vcr_ethernet_data() {
//     etl::optional<hytech_msgs_VCRData_s> protoc_struct = handle_ethernet_socket_receive<hytech_msgs_VCRData_s_size,
//     hytech_msgs_VCRData_s>(&VCFEthernetInterface::VCF_socket, &hytech_msgs_VCRData_s_msg);

//     return HT_TASK::TaskResponse::YIELD;
// }


HT_TASK::TaskResponse run_dash_GPIOs_task(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info)
{
    bool was_dim_btn_pressed =
        DashboardInterfaceInstance::instance().getDashboardStoredState().brightness_ctrl_btn_is_pressed; // NOLINT (linter thinks variable uninitialized)
    DashInputState_s current_state = DashboardInterfaceInstance::instance().getDashboardOutputs();

    if (!current_state.preset_btn_is_pressed) // preset btn tied to brightness control on schematic
    {
        VCRInterfaceInstance::instance().disablePedalsCalibration();
    }

    if (!current_state.data_btn_is_pressed)
    {
        VCRInterfaceInstance::instance().disableSteeringCalibration();
    }

    // Checks if dim btn has been clicked (falling edge)
    if (was_dim_btn_pressed && !current_state.brightness_ctrl_btn_is_pressed)
    {
        NeopixelControllerInstance::instance().dimNeopixels();
    }

    DashboardInterfaceInstance::instance().readIOExpander();

    DashboardInterfaceInstance::instance().syncDashboardStoredState();

    return HT_TASK::TaskResponse::YIELD;
}
