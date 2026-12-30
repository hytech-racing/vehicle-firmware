#include "VCREthernetInterface.hpp"

#include "hytech_msgs_version.h"


void VCREthernetInterface::init()
{
    EthernetIPDefsInstance::create();
    Ethernet.begin(
        EthernetIPDefsInstance::instance().vcr_ip,
        EthernetIPDefsInstance::instance().car_subnet,
        EthernetIPDefsInstance::instance().default_gateway);
    _vcr_data_send_socket.begin(EthernetIPDefsInstance::instance().VCRData_port);
    _vcf_data_recv_socket.begin(EthernetIPDefsInstance::instance().VCFData_port);
}

hytech_msgs_VCRData_s VCREthernetInterface::makeVCRDataMsg(
    const ADCInterface& adc_interface,
    const DrivetrainDynamicReport_s& drivetrain_data,
    const VCFInterface& vcf_interface,
    const VehicleStateMachine& vehicle_state_machine,
    const DrivetrainSystem& drivetrain_system,
    const InverterInterface& fl_inverter,
    const InverterInterface& fr_inverter,
    const InverterInterface& rl_inverter,
    const InverterInterface& rr_inverter,
    const VCRControls& vcr_controls)
{
    auto fw_version_hash = convert_version_to_char_arr(device_status_t::firmware_version);
    hytech_msgs_VCRData_s out = {};

    // has_data
    out.has_current_sensor_data = true;
    out.has_drivetrain_data = true;

    out.drivetrain_data.has_measuredMagnetizingCurrents = true;
    out.drivetrain_data.has_measuredSpeeds = true;
    out.drivetrain_data.has_measuredTorqueCurrents = true;
    out.drivetrain_data.has_measuredTorques = true;

    out.has_ethernet_is_linked = true;
    out.has_firmware_version_info = true;
    out.has_rear_loadcell_data = true;
    out.has_rear_suspot_data = true;
    out.has_vcr_shutdown_data = true;
    out.has_tcmux_status = true;
    out.has_msg_versions = true;
    out.has_status = true;

    // RearLoadCellData_s
    out.rear_loadcell_data.RL_loadcell_analog = static_cast<uint32_t>(adc_interface.getFilteredRLLoadCell());
    out.rear_loadcell_data.RR_loadcell_analog = static_cast<uint32_t>(adc_interface.getFilteredRRLoadCell());

    // RearSusPotData_s
    out.rear_suspot_data.RL_sus_pot_analog = static_cast<uint32_t>(adc_interface.getRLSusPot().conversion);
    out.rear_suspot_data.RR_sus_pot_analog = static_cast<uint32_t>(adc_interface.getRRSusPot().conversion);

    // ShutdownSensingData_s
    // TODO: HT11 has SHDN_H-L on the ADS7953 (adc_interface.getShdnH()..getShdnL()) and BSPD/VCR/BMS/IMD OK senses on
    //       Teensy pins (getTeensyReads()). Wire these once the thresholds are known.
    out.vcr_shutdown_data.i_shutdown_in = false;    // shared_state.interface_data.shutdown_sensing_data.i_shutdown_in;
    out.vcr_shutdown_data.j_bspd_relay = false;     // shared_state.interface_data.shutdown_sensing_data.j_bspd_relay;
    out.vcr_shutdown_data.k_watchdog_relay = false; // shared_state.interface_data.shutdown_sensing_data.k_watchdog_relay;
    out.vcr_shutdown_data.l_bms_relay = false;      // shared_state.interface_data.shutdown_sensing_data.l_bms_relay;
    out.vcr_shutdown_data.m_imd_relay = false;      // shared_state.interface_data.shutdown_sensing_data.m_imd_relay;

    // TODO: These came from the IO expander, which this VCR revision does not have. Fill them in once their new source is known.
    out.vcr_shutdown_data.bspd_is_ok = false;
    out.vcr_shutdown_data.watchdog_is_ok = false;
    out.vcr_shutdown_data.bms_is_ok = false;
    out.vcr_shutdown_data.imd_is_ok = false;

    // VCREthernetLinkData_s
    // TODO: Link sense pins were on the IO expander. vcf_link comes from the VCF Ethernet heartbeat, the rest still need a source.
    out.ethernet_is_linked.acu_link = false;
    out.ethernet_is_linked.drivebrain_link = false;
    out.ethernet_is_linked.teensy_link = false;
    out.ethernet_is_linked.ubiquiti_link = false;
    out.ethernet_is_linked.vcf_link = isVCFLinked(sys_time::hal_millis());

    // veh_vec<InverterData>
    _copyInverterData(fl_inverter.get_all_inverter_data(), out.inverter_data.FL);
    out.inverter_data.has_FL = true;
    _copyInverterData(fr_inverter.get_all_inverter_data(), out.inverter_data.FR);
    out.inverter_data.has_FR = true;
    _copyInverterData(rl_inverter.get_all_inverter_data(), out.inverter_data.RL);
    out.inverter_data.has_RL = true;
    _copyInverterData(rr_inverter.get_all_inverter_data(), out.inverter_data.RR);
    out.inverter_data.has_RR = true;

    // CurrentSensorData_s
    // TODO: GLV sense, BSPD current / reference, and brake / current high senses are no longer wired to the VCR ADC
    //       on HT11. Send 0 until they have a new source (or remove the fields).
    out.current_sensor_data.twentyfour_volt_sensor = 0.0f;
    out.current_sensor_data.current_sensor_unfiltered = 0.0f;
    out.current_sensor_data.current_refererence_unfiltered = 0.0f;
    out.current_sensor_data.bpsd_brake_high_sense = false;
    out.current_sensor_data.bspd_current_high_sense = false;
    out.current_sensor_data.lv_bat_current_sensor_A = 0.0f; // TODO: no LV battery current sensor source (the ADS112 maintenance panel ADC was removed)


    // DrivetrainDynamicReport_s
    out.drivetrain_data.measuredInverterFLPackVoltage = drivetrain_data.measuredInverterFLPackVoltage;

    _copyVehVecMembers(drivetrain_data.measuredSpeeds, out.drivetrain_data.measuredSpeeds);
    _copyVehVecMembers(drivetrain_data.measuredTorques, out.drivetrain_data.measuredTorques);
    _copyVehVecMembers(drivetrain_data.measuredTorqueCurrents, out.drivetrain_data.measuredTorqueCurrents);
    _copyVehVecMembers(drivetrain_data.measuredMagnetizingCurrents, out.drivetrain_data.measuredMagnetizingCurrents);

    // TorqueControllerMuxStatus
    out.tcmux_status.active_error = (hytech_msgs_TorqueControllerMuxError_e)vcr_controls.get_tc_mux_status().active_error;
    out.tcmux_status.active_controller_mode = (hytech_msgs_ControllerMode_e)vcr_controls.get_tc_mux_status().active_controller_mode;
    out.tcmux_status.active_torque_limit_enum = (hytech_msgs_TorqueLimit_e)vcr_controls.get_tc_mux_status().active_torque_limit_enum;
    out.tcmux_status.active_torque_limit_value = vcr_controls.get_tc_mux_status().active_torque_limit_value;
    out.tcmux_status.output_is_bypassing_limits = vcr_controls.get_tc_mux_status().output_is_bypassing_limits;

    // Buzzer
    out.buzzer_is_active = false; // TODO: was get_glv().conversion (GLV sense is no longer on the ADC); needs a real buzzer source

    /* Firmware Version */
    out.has_firmware_version_info = true;
    out.firmware_version_info.project_is_dirty = device_status_t::project_is_dirty;
    out.firmware_version_info.project_on_main_or_master = device_status_t::project_on_main_or_master;
    std::copy(fw_version_hash.begin(), fw_version_hash.end(), out.firmware_version_info.git_hash);
    out.has_msg_versions = true;
    out.msg_versions.ht_can_version = HT_CAN_VERSION;

    // working with bytes in nanopb
    std::string_view version_view(version);
    const size_t version_len = std::min(version_view.size(), sizeof(out.msg_versions.ht_proto_version.bytes));
    out.msg_versions.ht_proto_version.size = version_len;
    std::copy(version_view.begin(), version_view.begin() + version_len, std::begin(out.msg_versions.ht_proto_version.bytes));

    // VCR Status
    // const char* state_label = "UNKNOWN";
    out.status.vehicle_state = static_cast<hytech_msgs_VehicleState_e>(vehicle_state_machine.get_state());
    out.status.drivetrain_state = static_cast<hytech_msgs_DrivetrainState_e>(drivetrain_system.get_state());

    out.status.drivebrain_controller_timing_failure = vcr_controls.drivebrain_timing_failure();
    out.status.drivebrain_is_in_control = vcr_controls.drivebrain_is_in_control();

    out.status.pedals_heartbeat_ok = vcf_interface.get_latest_data().stamped_pedals.heartbeat_ok;

    return out;
}

void VCREthernetInterface::_copyInverterData(const InverterFeedbackData_s& original, hytech_msgs_InverterData_s& destination)
{
    // Status
    destination.system_ready = original.status.system_ready;
    destination.error = original.status.error;
    destination.warning = original.status.warning;
    destination.quit_dc_on = original.status.quit_dc_on;
    destination.dc_on = original.status.dc_on;
    destination.quit_inverter_on = original.status.quit_inverter_on;
    destination.inverter_on = original.status.inverter_on;
    destination.derating_on = original.status.derating_on;
    destination.dc_bus_voltage = original.status.dc_bus_voltage;
    destination.diagnostic_number = original.status.diagnostic_number;

    // Temps
    destination.igbt_temp = original.temps.igbt_temp;
    destination.inverter_temp = original.temps.inverter_temp;
    destination.motor_temp = original.temps.motor_temp;

    // Power

    // Motor Mechanics
    destination.actual_power = original.motor_mechanics.actual_power;
    destination.actual_motor_torque = original.motor_mechanics.actual_torque;
    destination.speed_rpm = original.motor_mechanics.actual_speed;

    // Control Feedback
    destination.commanded_torque = 0; // TODO: figure out if this is actually used / updated
    destination.feedback_torque = 0;  // TODO: figure out if this is actually used / updated
}

void VCREthernetInterface::sendVCRDataMsg(const hytech_msgs_VCRData_s& msg)
{
    handle_ethernet_socket_send_pb<hytech_msgs_VCRData_s_size>(
        EthernetIPDefsInstance::instance().drivebrain_ip,
        EthernetIPDefsInstance::instance().VCRData_port,
        &_vcr_data_send_socket,
        msg,
        hytech_msgs_VCRData_s_fields);

    handle_ethernet_socket_send_pb<hytech_msgs_VCRData_s_size>(
        EthernetIPDefsInstance::instance().vcf_ip,
        EthernetIPDefsInstance::instance().VCRData_port,
        &_vcr_data_send_socket,
        msg,
        hytech_msgs_VCRData_s_fields);
}

void VCREthernetInterface::receiveVCFDataMsg(unsigned long curr_millis)
{
    const etl::optional<hytech_msgs_VCFData_s> msg =
        handle_ethernet_socket_receive<hytech_msgs_VCFData_s_size, hytech_msgs_VCFData_s>(&_vcf_data_recv_socket, hytech_msgs_VCFData_s_fields);

    if (msg)
    {
        _latest_vcf_data = *msg;
        _last_vcf_data_recv_millis = curr_millis;
        _has_received_vcf_data = true;
    }
}

bool VCREthernetInterface::isVCFLinked(unsigned long curr_millis) const
{
    return _has_received_vcf_data && (curr_millis - _last_vcf_data_recv_millis) <= VCF_LINK_TIMEOUT_MS;
}
