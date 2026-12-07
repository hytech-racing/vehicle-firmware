#include "CoreRDCCANInterface.hpp"
#include "SystemTimeInterface.h"
#include "ht_can.h"

void FDCInterface::receiveEbsPressure(const CAN_message_t& msg, unsigned long curr_millis)
{
    if (msg.len < EBS_DATA_DLC)
    {
        return;
    }

    EBS_DATA_t ebs_data;

    Unpack_EBS_DATA_ht_can(&ebs_data, &msg.buf[0], msg.len);

    _current_ebs_data.pressure_1 = ebs_data.ebs_air_pressure_1;
    _current_ebs_data.pressure_2 = ebs_data.ebs_air_pressure_2;
    _current_ebs_data.supervisor_ok = ebs_data.ebs_supervisor_ok;
    _current_ebs_data.ebs_engaged = ebs_data.ebs_engaged;

    SolenoidState_s incoming_solenoid_data{};
    incoming_solenoid_data.solenoid_1_on = ebs_data.ebs_solenoid_1_on;
    incoming_solenoid_data.solenoid_2_on = ebs_data.ebs_solenoid_2_on;

    const auto& previous_solenoid_data = _current_ebs_data.reported_solenoids;
    const bool solenoid_state_changed = previous_solenoid_data.solenoid_1_on != incoming_solenoid_data.solenoid_1_on
                                        || previous_solenoid_data.solenoid_2_on != incoming_solenoid_data.solenoid_2_on;
    const bool feedback_was_stale = curr_millis - _current_ebs_data.pressure_last_recv_millis > RDCConstants::EBS_FEEDBACK_TIMEOUT_MS;

    if (!_current_ebs_data.received || solenoid_state_changed || feedback_was_stale)
    {
        _current_ebs_data.solenoid_state_since_millis = curr_millis;
    }

    _current_ebs_data.reported_solenoids = incoming_solenoid_data;
    _current_ebs_data.received = true;

#if RDC_DEBUG_PRINT
    ++_diagnostics.ebs_rx_frames;
    _diagnostics.reported_ebs_engaged = ebs_data.ebs_engaged;
    _diagnostics.reported_pressure_ok = ebs_data.ebs_pressure_ok;
    _diagnostics.solenoids[0].reported_on = incoming_solenoid_data.solenoid_1_on;
    _diagnostics.solenoids[1].reported_on = incoming_solenoid_data.solenoid_2_on;
    _diagnostics.solenoids[0].reported_on_frames += _diagnostics.solenoids[0].reported_on;
    _diagnostics.solenoids[1].reported_on_frames += _diagnostics.solenoids[1].reported_on;
#endif

    if (!_pressure_heartbeat_init_ok)
    {
        _pressure_heartbeat_init_ok = true;
    }
    _current_ebs_data.pressure_last_recv_millis = curr_millis;
}

void FDCInterface::receiveBrakeData(const CAN_message_t& msg, unsigned long curr_millis)
{
    if (msg.len < BRAKE_PRESSURE_DLC)
    {
        return;
    }
    BRAKE_PRESSURE_t brake_data;

    Unpack_BRAKE_PRESSURE_ht_can(&brake_data, &msg.buf[0], msg.len);

    _current_brake_data.brake_fluid_pressure_data_front = brake_data.brake_pressure_1;
    _current_brake_data.brake_fluid_pressure_data_rear = brake_data.brake_pressure_2;
    _current_brake_data.received = true;
    _current_brake_data.last_recv_millis = curr_millis;

#if RDC_DEBUG_PRINT
    ++_diagnostics.brake_rx_frames;
    _diagnostics.brake_last_rx_ms = curr_millis;
#endif
}

void FDCInterface::receiveDVMission(const CAN_message_t& msg, unsigned long curr_millis)
{
    FDC_DRIVERLESS_MISSION_t dv_mission;

    Unpack_FDC_DRIVERLESS_MISSION_ht_can(&dv_mission, &msg.buf[0], msg.len);
    _current_dv_mission = static_cast<DriverlessMission_e>(dv_mission.driverless_mission);
#if RDC_DEBUG_PRINT
    ++_diagnostics.mission_rx_frames;
    _diagnostics.mission_last_rx_ms = curr_millis;
#endif
}

bool FDCInterface::ebsOperational() const
{
    return _current_ebs_data.received
           && getEbsSupervisorStatus()
           && getEbsPressureOk()
           && sys_time::hal_millis() - _current_ebs_data.pressure_last_recv_millis <= RDCConstants::EBS_FEEDBACK_TIMEOUT_MS;
}

void FDCInterface::setFDCControl(bool continue_toggle_ebs_supervisor, SolenoidState_s requested_solenoids)
{
    _fdc_control.toggle_watchdog = continue_toggle_ebs_supervisor;
    _fdc_control.requested_solenoids = requested_solenoids;
#if RDC_DEBUG_PRINT
    _diagnostics.solenoids[0].request_calls += requested_solenoids.solenoid_1_on;
    _diagnostics.solenoids[1].request_calls += requested_solenoids.solenoid_2_on;
#endif
}

#if RDC_DEBUG_PRINT
void FDCInterface::recordControlEnqueue(const DRIVERLESS_STATUS_AND_STARTUP_t& status)
{
    ++_diagnostics.control_enqueues;
    _diagnostics.last_enqueued_solenoids.solenoid_1_on = status.activate_ebs_solenoid_1;
    _diagnostics.last_enqueued_solenoids.solenoid_2_on = status.activate_ebs_solenoid_2;
    _diagnostics.solenoids[0].enqueue_calls += status.activate_ebs_solenoid_1;
    _diagnostics.solenoids[1].enqueue_calls += status.activate_ebs_solenoid_2;
}

void FDCInterface::recordControlCanWrite(const CAN_message_t& msg, bool accepted)
{
    DRIVERLESS_STATUS_AND_STARTUP_t status{};
    Unpack_DRIVERLESS_STATUS_AND_STARTUP_ht_can(&status, msg.buf, msg.len);
    if (accepted)
    {
        ++_diagnostics.control_can_accepted;
        _diagnostics.solenoids[0].can_accepted += status.activate_ebs_solenoid_1;
        _diagnostics.solenoids[1].can_accepted += status.activate_ebs_solenoid_2;
    }
    else
    {
        ++_diagnostics.control_can_rejected;
        _diagnostics.solenoids[0].can_rejected += status.activate_ebs_solenoid_1;
        _diagnostics.solenoids[1].can_rejected += status.activate_ebs_solenoid_2;
    }
}
#endif
