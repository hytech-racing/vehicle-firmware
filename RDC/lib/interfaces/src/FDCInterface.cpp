#include "FDCInterface.hpp"

#include "ht_can.h"

void FDCInterface::receiveVCFDataCANMsg(const CANFD_message_t& msg, unsigned long curr_millis)
{
    VCF_DATA_t vcf_msg;
    Unpack_VCF_DATA_ht_can(&vcf_msg, &msg.buf[0], msg.len);

    /* EBSData_s */
    _current_ebs_data.pressure_1 = vcf_msg.ebs_air_pressure_1;
    _current_ebs_data.pressure_2 = vcf_msg.ebs_air_pressure_2;
    // TODO: VCF_DATA has no EBS supervisor OK bit, so supervisor_ok is never updated (it used to come from EBS_DATA).

    if (!_pressure_heartbeat_init_ok)
    {
        _pressure_heartbeat_init_ok = true;
    }
    _current_ebs_data.pressure_last_recv_millis = curr_millis;

    /* BrakeFluidPressureData_s (front = FL, rear = FR) */
    _current_brake_data.brake_fluid_pressure_data_front = vcf_msg.fl_brake_pressure;
    _current_brake_data.brake_fluid_pressure_data_rear = vcf_msg.fr_brake_pressure;
}

void FDCInterface::receiveDVMission(const CAN_message_t& msg, unsigned long curr_millis)
{
    FDC_DRIVERLESS_MISSION_t dv_mission;

    Unpack_FDC_DRIVERLESS_MISSION_ht_can(&dv_mission, &msg.buf[0], msg.len);
    _current_dv_mission = static_cast<DriverlessMission_e>(dv_mission.driverless_mission);
}

void FDCInterface::setFDCControl(bool continue_toggle_ebs_supervisor, uint8_t activate_ebs_solenoid_id)
{
    _fdc_control.toggle_watchdog = continue_toggle_ebs_supervisor;
    _fdc_control.activate_ebs_solenoid_id = activate_ebs_solenoid_id;
}
