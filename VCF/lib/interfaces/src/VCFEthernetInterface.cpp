#include "VCFEthernetInterface.hpp"

#include "hytech_msgs_version.h"


void VCFEthernetInterface::init()
{
    EthernetIPDefsInstance::create();
    Ethernet.begin(
        EthernetIPDefsInstance::instance().vcf_ip,
        EthernetIPDefsInstance::instance().car_subnet,
        EthernetIPDefsInstance::instance().default_gateway);
    _vcf_data_send_socket.begin(EthernetIPDefsInstance::instance().VCFData_port);
    _vcr_data_recv_socket.begin(EthernetIPDefsInstance::instance().VCRData_port);
}


hytech_msgs_VCFData_s VCFEthernetInterface::makeVCFDataETHMsg(ADCInterface& adc_int, DashboardInterface& dash_int, PedalsSystem& pedals_sys,
                                                            SteeringSystem& steering_sys, VCFIRTempInterface& ir_temp_int)
{
    hytech_msgs_VCFData_s out = {};

    // has_value
    out.has_dash_input_state = true;
    out.has_front_loadcell_data = true;
    out.has_front_suspot_data = true;
    out.has_pedals_system_data = true;
    out.has_steering_data = true;
    out.has_steering_system_data = true;
    out.has_vcf_ethernet_link_data = true;
    out.has_vcf_shutdown_data = true;
    out.has_brake_pressure_data = true;
    out.has_brake_rotor_temp_data = true;

    // ADC: Load cells
    out.front_loadcell_data.FL_loadcell_analog = static_cast<uint32_t>(adc_int.getFilteredFLLoadCell());
    out.front_loadcell_data.FR_loadcell_analog = static_cast<uint32_t>(adc_int.getFilteredFRLoadCell());

    // ADC: Sus pots (raw counts)
    out.front_suspot_data.FL_sus_pot_analog = static_cast<uint32_t>(adc_int.getFLSuspot().raw);
    out.front_suspot_data.FR_sus_pot_analog = static_cast<uint32_t>(adc_int.getFRSuspot().raw);

    // ADC: Steering
    // uhh this might be wrong??
    out.steering_data.analog_steering_degrees = adc_int.getAnalogSteering1().conversion;
    out.steering_data.digital_steering_analog = adc_int.getAnalogSteering2().conversion;

    // ADC: Brake pressure. The proto still says front / rear, they now hold FL / FR
    out.brake_pressure_data.front_brake_pressure = adc_int.getFLBrakePressure().conversion;
    out.brake_pressure_data.rear_brake_pressure = adc_int.getFRBrakePressure().conversion;

    // Brake rotor temps
    const IRTempAllSensorData_s ir_temp_data = ir_temp_int.getIRTempData();
    out.brake_rotor_temp_data.fl_max_brake_rotor_temp = ir_temp_data.left_sensor.max_temp;
    out.brake_rotor_temp_data.fl_avg_brake_rotor_temp = ir_temp_data.left_sensor.avg_temp;
    out.brake_rotor_temp_data.fr_max_brake_rotor_temp = ir_temp_data.right_sensor.max_temp;
    out.brake_rotor_temp_data.fr_avg_brake_rotor_temp = ir_temp_data.right_sensor.avg_temp;

    // Dash
    out.dash_input_state.dim_btn_is_pressed = dash_int.getDashboardOutputs().brightness_ctrl_btn_is_pressed;
    out.dash_input_state.preset_btn_is_pressed = dash_int.getDashboardOutputs().preset_btn_is_pressed;
    out.dash_input_state.mc_reset_btn_is_pressed = dash_int.getDashboardOutputs().mc_reset_btn_is_pressed;
    out.dash_input_state.mode_btn_is_pressed = 0;
    out.dash_input_state.start_btn_is_pressed = dash_int.getDashboardOutputs().start_btn_is_pressed;
    out.dash_input_state.data_btn_is_pressed = dash_int.getDashboardOutputs().data_btn_is_pressed;
    out.dash_input_state.left_paddle_is_pressed = 0;
    out.dash_input_state.right_paddle_is_pressed = dash_int.getDashboardOutputs().BUTTON_2;
    out.dash_input_state.dial_state = (hytech_msgs_ControllerMode_e)(dash_int.getDashboardOutputs().dial_state);

    // Ethernet link data
    out.vcf_ethernet_link_data.vcr_link = isVCRLinked(sys_time::hal_millis());
    out.vcf_ethernet_link_data.teensy_link = 1;
    out.vcf_ethernet_link_data.dash_link = 1;

    // Steering System
    out.steering_system_data.analog_raw = steering_sys.getSteeringSystemData().analog_raw;
    out.steering_system_data.digital_raw = steering_sys.getSteeringSystemData().digital_raw;
    out.steering_system_data.analog_steering_angle = steering_sys.getSteeringSystemData().analog_steering_angle;
    out.steering_system_data.digital_steering_angle = steering_sys.getSteeringSystemData().digital_steering_angle;
    out.steering_system_data.output_steering_angle = steering_sys.getSteeringSystemData().output_steering_angle;
    out.steering_system_data.analog_steering_velocity_deg_s = steering_sys.getSteeringSystemData().analog_steering_velocity_deg_s;
    out.steering_system_data.digital_steering_velocity_deg_s = steering_sys.getSteeringSystemData().digital_steering_velocity_deg_s;
    out.steering_system_data.digital_oor_implausibility = steering_sys.getSteeringSystemData().digital_oor_implausibility;
    out.steering_system_data.analog_oor_implausibility = steering_sys.getSteeringSystemData().analog_oor_implausibility;
    out.steering_system_data.sensor_disagreement_implausibility = steering_sys.getSteeringSystemData().sensor_disagreement_implausibility;
    out.steering_system_data.dtheta_exceeded_analog = steering_sys.getSteeringSystemData().dtheta_exceeded_analog;
    out.steering_system_data.dtheta_exceeded_digital = steering_sys.getSteeringSystemData().dtheta_exceeded_digital;
    out.steering_system_data.both_sensors_fail = steering_sys.getSteeringSystemData().both_sensors_fail;
    out.steering_system_data.interface_sensor_error = steering_sys.getSteeringSystemData().interface_sensor_error;

    // Pedals system
    out.pedals_system_data.accel_is_implausible = pedals_sys.getPedalsSystemData().is_accel_pedal_implausible;
    out.pedals_system_data.brake_is_implausible = pedals_sys.getPedalsSystemData().brake_is_implausible;
    out.pedals_system_data.brake_is_pressed = pedals_sys.getPedalsSystemData().is_brake_pressed;
    out.pedals_system_data.accel_is_pressed = pedals_sys.getPedalsSystemData().is_accel_pressed;
    out.pedals_system_data.mech_brake_is_active = pedals_sys.getPedalsSystemData().is_mech_brake_active;
    out.pedals_system_data.brake_and_accel_pressed_implausibility_high = pedals_sys.getPedalsSystemData().brake_and_accel_pressed_implausibility_high;
    out.pedals_system_data.implausibility_has_exceeded_max_duration = pedals_sys.getPedalsSystemData().implausibility_has_exceeded_max_duration;
    out.pedals_system_data.accel_percent = pedals_sys.getPedalsSystemData().accel_percent;
    out.pedals_system_data.brake_percent = pedals_sys.getPedalsSystemData().brake_percent;
    out.pedals_system_data.regen_percent = pedals_sys.getPedalsSystemData().regen_percent;

    // Shutdown Senses
    out.vcf_shutdown_data.d_inertia_switch_out_read = adc_int.getShdnD().conversion;
    out.vcf_shutdown_data.d_inertia_switch = adc_int.getShdnD().conversion > SHDN_HIGH_THRESHOLD;
    out.vcf_shutdown_data.h_driver_brb_out_read = adc_int.getShdnH().conversion;
    out.vcf_shutdown_data.h_driver_brb = adc_int.getShdnH().conversion > SHDN_HIGH_THRESHOLD;

    /* Firmware Version */
    out.has_firmware_version_info = true;
    out.firmware_version_info.project_is_dirty = device_status_t::project_is_dirty;
    out.firmware_version_info.project_on_main_or_master = device_status_t::project_on_main_or_master;
    const auto ver_hash = convert_version_to_char_arr(device_status_t::firmware_version);
    std::copy(ver_hash.begin(), ver_hash.end(), std::begin(out.firmware_version_info.git_hash));
    out.has_msg_versions = true;
    out.msg_versions.ht_can_version = HT_CAN_VERSION;

    // working with bytes in nanopb
    std::string_view version_view(version);
    const size_t version_len = std::min(version_view.size(), sizeof(out.msg_versions.ht_proto_version.bytes));
    out.msg_versions.ht_proto_version.size = version_len;
    std::copy(version_view.begin(), version_view.begin() + version_len, std::begin(out.msg_versions.ht_proto_version.bytes));

    return out;
}

void VCFEthernetInterface::sendVCFDataETHMsg(const hytech_msgs_VCFData_s& msg)
{
    handleEthernetSocketSend<hytech_msgs_VCFData_s_size>(
        EthernetIPDefsInstance::instance().vcr_ip,
        EthernetIPDefsInstance::instance().VCFData_port,
        &_vcf_data_send_socket,
        msg,
        hytech_msgs_VCFData_s_fields);

    handleEthernetSocketSend<hytech_msgs_VCFData_s_size>(
        EthernetIPDefsInstance::instance().drivebrain_ip,
        EthernetIPDefsInstance::instance().VCFData_port,
        &_vcf_data_send_socket,
        msg,
        hytech_msgs_VCFData_s_fields);
}

void VCFEthernetInterface::receiveVCRDataETHMsg(unsigned long curr_millis)
{
    const etl::optional<hytech_msgs_VCRData_s> msg =
        handleEthernetSocketReceive<hytech_msgs_VCRData_s_size, hytech_msgs_VCRData_s>(&_vcr_data_recv_socket, hytech_msgs_VCRData_s_fields);

    if (msg)
    {
        _latest_vcr_data = *msg;
        _last_vcr_data_recv_millis = curr_millis;
        _has_received_vcr_data = true;
    }
}

bool VCFEthernetInterface::isVCRLinked(unsigned long curr_millis) const
{
    return _has_received_vcr_data && (curr_millis - _last_vcr_data_recv_millis) <= VCR_LINK_TIMEOUT_MS;
}