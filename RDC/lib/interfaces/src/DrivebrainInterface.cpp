#include "DrivebrainInterface.hpp"

#include "RDC_Constants.hpp"
#include "SystemTimeInterface.h"

// void DrivebrainInterface::receiveDriverlessState(const CAN_message_t &msg, unsigned long curr_millis)
// {
//     DRIVERLESS_SYSTEM_STATUS_t driverless_state_msg;
//     Unpack_DRIVERLESS_SYSTEM_STATUS_ht_can(&driverless_state_msg, &msg.buf[0], msg.len);
//     _driverless_state = static_cast<DriverlessSystemState_e>(driverless_state_msg.driverless_state);
// }

void DrivebrainInterface::receiveVehicleState(const CAN_message_t& msg, unsigned long curr_millis)
{
    if (msg.len < CAR_STATES_DLC)
    {
        return;
    }
    CAR_STATES_t car_state_msg;
    Unpack_CAR_STATES_ht_can(&car_state_msg, &msg.buf[0], msg.len);
    _vehicle_state = static_cast<VehicleState_e>(car_state_msg.vehicle_state);
    _vehicle_state_received = true;
    _vehicle_state_recv_ms = curr_millis;
}

VehicleState_e DrivebrainInterface::getFreshVehicleState()
{
    if (!_vehicle_state_received || sys_time::hal_millis() - _vehicle_state_recv_ms > RDCConstants::VEHICLE_STATE_TIMEOUT_MS)
    {
        return VehicleState_e::TRACTIVE_SYSTEM_NOT_ACTIVE;
    }
    return _vehicle_state;
}
