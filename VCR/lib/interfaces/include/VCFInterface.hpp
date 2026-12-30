#ifndef VCF_INTERFACE_HPP
#define VCF_INTERFACE_HPP

/* ETL Library */
#include <etl/singleton.h>

/* External Includes */
#include "SharedFirmwareTypes.h"
#include "ht_can.h"
#include "shared_types.hpp"

#include <FlexCAN_T4.h>

/* Local Interface Includes */
#include "SystemTimeInterface.h"

struct VCFCANInterfaceData_s
{
    StampedPedalsSystemData_s stamped_pedals;
    StampedSteeringSystemData_s stamped_steering;
    DashInputState_s dash_input_state;
    FrontLoadCellData_s front_loadcell_data;
    FrontSusPotData_s front_suspot_data;
    EBSData_s ebs_data;                           // only the air pressures + last receive time are filled in (VCF has no EBS status)
    BrakeFluidPressureData_s brake_pressure_data; // front = FL, rear = FR (raw counts, RDC converts to psi)
};

class VCFInterface
{
  public:
    VCFInterface() = delete;

    VCFInterface(unsigned long init_millis, unsigned long max_heartbeat_interval_ms)
        : _max_heartbeat_interval_ms(max_heartbeat_interval_ms)
    {
        _curr_data.stamped_pedals.last_recv_millis = 0;
        _curr_data.stamped_steering.last_recv_millis = 0;
        _curr_data.stamped_pedals.heartbeat_ok = false;
        _curr_data.stamped_steering.heartbeat_ok = false;
    };

    bool is_start_button_pressed() { return _curr_data.dash_input_state.start_btn_is_pressed; }

    bool is_brake_pressed() { return _curr_data.stamped_pedals.pedals_data.is_brake_pressed; }

    bool is_drivetrain_reset_pressed() { return _curr_data.dash_input_state.mc_reset_btn_is_pressed; }

    bool is_recalibrate_pedals_button_pressed() { return _curr_data.dash_input_state.preset_btn_is_pressed; }

    bool is_recalibrate_steering_button_pressed() { return _curr_data.dash_input_state.data_btn_is_pressed; }

    bool is_pedals_heartbeat_not_ok() { return !_curr_data.stamped_pedals.heartbeat_ok; }

    bool is_steering_heartbeat_not_ok() { return !_curr_data.stamped_steering.heartbeat_ok; }

    void reset_pedals_heartbeat();

    void reset_steering_heartbeat();

    /**
     * @brief Decodes the VCF_DATA CAN FD message from TELEM. It holds PedalsSystemData_s, SteeringSystemData_s, DashInputState_s,
     *        FrontLoadCellData_s, FrontSusPotData_s, EBSData_s (air pressures) and BrakeFluidPressureData_s. Also updates the
     *        pedals and steering heartbeats.
     */
    void receiveVCFDataCANMsg(const CANFD_message_t& msg, unsigned long curr_millis);

    VCFCANInterfaceData_s get_latest_data() const;

    /**
     * @brief Latest EBS air pressures from VCF. Unlike get_latest_data(), does not re-evaluate the heartbeats.
     */
    const EBSData_s& getEBSData() const { return _curr_data.ebs_data; }

    /**
     * @brief Latest hydraulic brake pressures from VCF. Unlike get_latest_data(), does not re-evaluate the heartbeats.
     */
    const BrakeFluidPressureData_s& getBrakePressureData() const { return _curr_data.brake_pressure_data; }

    void send_buzzer_start_message();

    void send_recalibrate_pedals_message();

    void send_recalibrate_steering_message();

    void enqueue_torque_mode_LED_message(TorqueLimit_e torque_mode);

    void enqueue_vehicle_state_message(VehicleState_e vehicle_state, DrivetrainState_e drivetrain_state, bool db_is_in_ctrl);

  private:
    mutable VCFCANInterfaceData_s _curr_data;
    unsigned long _max_heartbeat_interval_ms;
    mutable bool _first_received_message_heartbeat_init = false;
};

using VCFInterfaceInstance = etl::singleton<VCFInterface>;

#endif // __VCFINTERFACE_H__
