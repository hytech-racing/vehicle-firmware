#include "RDCInterface.hpp"

#include "VCRCANInterfaceImpl.hpp"

void RDCInterface::enqueueEBSDataCANMsg(const EBSData_s& ebs_data)
{
    EBS_DATA_t ebs_msg = {};
    ebs_msg.ebs_air_pressure_1 = static_cast<uint8_t>(ebs_data.pressure_1);
    ebs_msg.ebs_air_pressure_2 = static_cast<uint8_t>(ebs_data.pressure_2);
    // TODO: VCF_DATA has no EBS status bits (engaged / pressure ok / supervisor ok / solenoids), so these go out as 0.
    //       RDC reads ebs_supervisor_ok from this message, so it will see the supervisor as not OK until there is a source.
    CAN_util::enqueue_msg(&ebs_msg, &Pack_EBS_DATA_ht_can, VCRCANInterfaceInstance::instance().rear_aux_can_tx_buffer);
}

void RDCInterface::enqueueBrakePressureCANMsg(const BrakeFluidPressureData_s& brake_pressure_data)
{
    BRAKE_PRESSURE_t brake_msg = {};
    brake_msg.brake_pressure_1 = brake_pressure_data.brake_fluid_pressure_data_front;
    brake_msg.brake_pressure_2 = brake_pressure_data.brake_fluid_pressure_data_rear;
    CAN_util::enqueue_msg(&brake_msg, &Pack_BRAKE_PRESSURE_ht_can, VCRCANInterfaceInstance::instance().rear_aux_can_tx_buffer);
}

void RDCInterface::enqueueCarStatesCANMsg(VehicleState_e vehicle_state, DrivetrainState_e drivetrain_state, bool db_is_in_ctrl)
{
    CAR_STATES_t state = {};
    state.vehicle_state = static_cast<uint8_t>(vehicle_state);
    state.drivetrain_state = static_cast<uint8_t>(drivetrain_state);
    state.drivebrain_in_control = db_is_in_ctrl;
    CAN_util::enqueue_msg(&state, &Pack_CAR_STATES_ht_can, VCRCANInterfaceInstance::instance().rear_aux_can_tx_buffer);
}
