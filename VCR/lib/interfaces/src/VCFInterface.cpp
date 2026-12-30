#include "VCFInterface.hpp"

#include "VCRCANInterfaceImpl.hpp"

void VCFInterface::receiveVCFDataCANMsg(const CANFD_message_t& msg, unsigned long curr_millis)
{
    VCF_DATA_t vcf_msg;
    Unpack_VCF_DATA_ht_can(&vcf_msg, &msg.buf[0], msg.len);

    /* PedalsSystemData_s */
    PedalsSystemData_s& pedals = _curr_data.stamped_pedals.pedals_data;
    pedals.is_accel_pedal_implausible = vcf_msg.accel_implausible;
    pedals.brake_is_implausible = vcf_msg.brake_implausible;
    pedals.brake_and_accel_pressed_implausibility_high = vcf_msg.brake_accel_implausibility;
    pedals.is_accel_pressed = vcf_msg.accel_pedal_active;
    pedals.is_brake_pressed = vcf_msg.brake_pedal_active;
    pedals.is_mech_brake_active = vcf_msg.mechanical_brake_active;
    pedals.implausibility_has_exceeded_max_duration = vcf_msg.implaus_exceeded_max_duration;
    pedals.accel_percent = HT_CAN_accel_pedal_ro_fromS(static_cast<float>(vcf_msg.accel_pedal_ro));
    pedals.brake_percent = HT_CAN_brake_pedal_ro_fromS(static_cast<float>(vcf_msg.brake_pedal_ro));

    /* SteeringSystemData_s */
    SteeringSystemData_s& steering = _curr_data.stamped_steering.steering_data;
    steering.analog_oor_implausibility = vcf_msg.steering_analog_oor;
    steering.both_sensors_fail = vcf_msg.steering_both_sensors_fail;
    steering.digital_oor_implausibility = vcf_msg.steering_digital_oor;
    steering.dtheta_exceeded_analog = vcf_msg.steering_dtheta_exceeded_analog;
    steering.dtheta_exceeded_digital = vcf_msg.steering_dtheta_exceeded_digital;
    steering.interface_sensor_error = vcf_msg.steering_interface_sensor_error;
    steering.sensor_disagreement_implausibility = vcf_msg.steering_sensor_disagreement;
    steering.output_steering_angle = HT_CAN_steering_output_steering_angle_ro_fromS(vcf_msg.steering_output_steering_angle_ro);
    steering.analog_raw = vcf_msg.steering_analog_raw;
    steering.digital_raw = vcf_msg.steering_digital_raw;

    /* DashInputState_s */
    DashInputState_s& dash = _curr_data.dash_input_state;
    dash.btn_dim_read_is_pressed = vcf_msg.dim_button;
    dash.brightness_ctrl_btn_is_pressed = vcf_msg.led_dimmer_button;
    dash.preset_btn_is_pressed = vcf_msg.preset_button; // pedal recalibration button
    dash.mc_reset_btn_is_pressed = vcf_msg.motor_controller_cycle_button;
    dash.start_btn_is_pressed = vcf_msg.start_button;
    dash.data_btn_is_pressed = vcf_msg.data_button_is_pressed;
    dash.BUTTON_2 = vcf_msg.right_shifter_button;
    dash.dial_state = static_cast<ControllerMode_e>(vcf_msg.dash_dial_mode);

    /* FrontLoadCellData_s + FrontSusPotData_s */
    _curr_data.front_loadcell_data.FL_loadcell_analog = vcf_msg.fl_load_cell;
    _curr_data.front_loadcell_data.FR_loadcell_analog = vcf_msg.fr_load_cell;
    _curr_data.front_loadcell_data.valid_FL_sample = true; // only sent over CAN if valid from VCF
    _curr_data.front_loadcell_data.valid_FR_sample = true;
    _curr_data.front_suspot_data.FL_sus_pot_analog = HT_CAN_fl_shock_pot_ro_fromS(vcf_msg.fl_shock_pot_ro);
    _curr_data.front_suspot_data.FR_sus_pot_analog = HT_CAN_fr_shock_pot_ro_fromS(vcf_msg.fr_shock_pot_ro);

    /* EBSData_s + BrakeFluidPressureData_s (forwarded to RDC) */
    _curr_data.ebs_data.pressure_1 = vcf_msg.ebs_air_pressure_1;
    _curr_data.ebs_data.pressure_2 = vcf_msg.ebs_air_pressure_2;
    _curr_data.ebs_data.pressure_last_recv_millis = curr_millis;
    _curr_data.brake_pressure_data.brake_fluid_pressure_data_front = vcf_msg.fl_brake_pressure;
    _curr_data.brake_pressure_data.brake_fluid_pressure_data_rear = vcf_msg.fr_brake_pressure;

    /* Heartbeats: pedals and steering now arrive in the same message */
    if (_curr_data.stamped_pedals.last_recv_millis == 0)
    {
        _first_received_message_heartbeat_init = true;
    }
    _curr_data.stamped_pedals.last_recv_millis = curr_millis;
    _curr_data.stamped_steering.last_recv_millis = curr_millis;
}

void VCFInterface::reset_pedals_heartbeat()
{
    _curr_data.stamped_pedals.heartbeat_ok = true;
}

void VCFInterface::reset_steering_heartbeat()
{
    _curr_data.stamped_steering.heartbeat_ok = true;
}

VCFCANInterfaceData_s VCFInterface::get_latest_data() const
{

    // only in the situation where the hearbeat has yet to be established or the heartbeat is ok do we re-evaluate the heartbeat.
    // if hearbeat is is not ok, the only thing that should be able to reset it is the state machine via the reset_pedals_heartbeat function
    if (_first_received_message_heartbeat_init || _curr_data.stamped_pedals.heartbeat_ok || _curr_data.stamped_steering.heartbeat_ok)
    {
        _first_received_message_heartbeat_init = false;
        _curr_data.stamped_pedals.heartbeat_ok = ((sys_time::hal_millis() - _curr_data.stamped_pedals.last_recv_millis) < _max_heartbeat_interval_ms);
        _curr_data.stamped_steering.heartbeat_ok = ((sys_time::hal_millis() - _curr_data.stamped_steering.last_recv_millis) < _max_heartbeat_interval_ms);
    }
    else
    {
        _curr_data.stamped_pedals.heartbeat_ok = false;
        _curr_data.stamped_steering.heartbeat_ok = false;
    }

    return _curr_data;
}

void VCFInterface::send_buzzer_start_message()
{
    DASHBOARD_BUZZER_CONTROL_t ctrl = {};
    ctrl.dash_buzzer_flag = true;
    ctrl.in_pedal_calibration_state = false;
    ctrl.in_steering_calibration_state = false;
    ctrl.torque_limit_enum_value = 0xFF; // MAX_VALUE indicates "ignore this value" //NOLINT
    CAN_util::enqueue_msg(&ctrl, &Pack_DASHBOARD_BUZZER_CONTROL_ht_can, VCRCANInterfaceInstance::instance().telem_can_tx_buffer);
}

void VCFInterface::send_recalibrate_pedals_message()
{
    DASHBOARD_BUZZER_CONTROL_t ctrl = {};
    ctrl.dash_buzzer_flag = false;
    ctrl.in_pedal_calibration_state = true;
    ctrl.in_steering_calibration_state = false;
    ctrl.torque_limit_enum_value = 0xFF; // MAX_VALUE indicates "ignore this value" //NOLINT
    CAN_util::enqueue_msg(&ctrl, &Pack_DASHBOARD_BUZZER_CONTROL_ht_can, VCRCANInterfaceInstance::instance().telem_can_tx_buffer);
}

void VCFInterface::send_recalibrate_steering_message()
{
    DASHBOARD_BUZZER_CONTROL_t ctrl = {};
    ctrl.dash_buzzer_flag = false;
    ctrl.in_pedal_calibration_state = false;
    ctrl.in_steering_calibration_state = true;
    ctrl.torque_limit_enum_value = 0xFF; // MAX_VALUE indicates "ignore this value" //NOLINT
    CAN_util::enqueue_msg(&ctrl, &Pack_DASHBOARD_BUZZER_CONTROL_ht_can, VCRCANInterfaceInstance::instance().telem_can_tx_buffer);
}

void VCFInterface::enqueue_torque_mode_LED_message(TorqueLimit_e torque_limit)
{
    DASHBOARD_BUZZER_CONTROL_t ctrl = {};
    ctrl.dash_buzzer_flag = false;
    ctrl.in_pedal_calibration_state = false;
    ctrl.in_steering_calibration_state = false;
    ctrl.torque_limit_enum_value = (uint8_t)torque_limit;
    CAN_util::enqueue_msg(&ctrl, &Pack_DASHBOARD_BUZZER_CONTROL_ht_can, VCRCANInterfaceInstance::instance().telem_can_tx_buffer);
}

void VCFInterface::enqueue_vehicle_state_message(VehicleState_e vehicle_state, DrivetrainState_e drivetrain_state, bool db_is_in_ctrl)
{
    CAR_STATES_t state = {};
    state.vehicle_state = static_cast<uint8_t>(vehicle_state);
    state.drivetrain_state = static_cast<uint8_t>(drivetrain_state);
    state.drivebrain_in_control = db_is_in_ctrl;
    CAN_util::enqueue_msg(&state, &Pack_CAR_STATES_ht_can, VCRCANInterfaceInstance::instance().telem_can_tx_buffer);
}
