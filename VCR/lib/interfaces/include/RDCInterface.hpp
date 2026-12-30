#ifndef RDC_INTERFACE_HPP
#define RDC_INTERFACE_HPP

/* ETL Library */
#include <etl/singleton.h>

/* External Includes */
#include "SharedFirmwareTypes.h"
#include "ht_can.h"

/**
 * @brief Interface for the messages VCR sends to RDC. RDC is on REAR_AUX, so every message here is a classic CAN frame
 *        queued on the REAR_AUX TX buffer.
 */
class RDCInterface
{
  public:
    RDCInterface() = default;

    /**
     * @brief Queues the EBS_DATA message (EBS air pressures from VCF) for RDC.
     */
    void enqueueEBSDataCANMsg(const EBSData_s& ebs_data);

    /**
     * @brief Queues the BRAKE_PRESSURE message (hydraulic brake pressures from VCF, raw counts) for RDC.
     */
    void enqueueBrakePressureCANMsg(const BrakeFluidPressureData_s& brake_pressure_data);

    /**
     * @brief Queues the CAR_STATES message (vehicle state, drivetrain state, drivebrain in control) for RDC.
     */
    void enqueueCarStatesCANMsg(VehicleState_e vehicle_state, DrivetrainState_e drivetrain_state, bool db_is_in_ctrl);
};

using RDCInterfaceInstance = etl::singleton<RDCInterface>;

#endif // RDC_INTERFACE_HPP
