#ifndef FDC_INTERFACE_H
#define FDC_INTERFACE_H

/* ETL Library */
#include "RDC_Constants.hpp"

#include <FlexCAN_T4.h>
#include <SharedFirmwareTypes.h>
#include <etl/singleton.h>
#include <ht_can.h>

struct BrakeData_s
{
    uint16_t brake_1_fluid_pressure;
    uint16_t brake_2_fluid_pressure;
};

struct FDCControl_s
{
    bool toggle_watchdog = false;
    SolenoidState_s requested_solenoids{};
};

#if RDC_DEBUG_PRINT
struct FDCSolenoidDiagnostics_s
{
    bool reported_on = false;
    uint32_t reported_on_frames = 0;
    uint32_t request_calls = 0;
    uint32_t enqueue_calls = 0;
    uint32_t can_accepted = 0;
    uint32_t can_rejected = 0;
};

struct FDCInterfaceDiagnostics_s
{
    FDCSolenoidDiagnostics_s solenoids[2];
    uint32_t ebs_rx_frames = 0;
    uint32_t brake_rx_frames = 0;
    uint32_t mission_rx_frames = 0;
    unsigned long brake_last_rx_ms = 0;
    unsigned long mission_last_rx_ms = 0;
    bool reported_ebs_engaged = false;
    bool reported_pressure_ok = false;
    uint32_t control_enqueues = 0;
    uint32_t control_can_accepted = 0;
    uint32_t control_can_rejected = 0;
    SolenoidState_s last_enqueued_solenoids{};
};
#endif

class FDCInterface

{
  public:
    FDCInterface() = delete;

    FDCInterface(unsigned long init_millis, unsigned long max_heartbeat_timeout_ms)
        : _max_heartbeat_timeout_ms(max_heartbeat_timeout_ms)
    {
        _current_ebs_data.pressure_last_recv_millis = 0;
        _current_ebs_data.pressure_heartbeat_ok = false;
    };

    void receiveEbsPressure(const CAN_message_t& msg, unsigned long curr_millis);
    void receiveBrakeData(const CAN_message_t& msg, unsigned long curr_millis);
    void receiveDVMission(const CAN_message_t& msg, unsigned long curr_millis);

    void setFDCControl(bool continue_toggle_ebs_supervisor, SolenoidState_s requested_solenoids);
    bool ebsOperational() const;

    void resetEbsHeartbeat() { _current_ebs_data.pressure_heartbeat_ok = true; }

    bool getEbsPressureOk() const
    {
        return _current_ebs_data.pressure_1 > RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI
               && _current_ebs_data.pressure_2 > RDCConstants::EBS_AIR_PRESSURE_THRESHOLD_PSI;
    }

    FDCControl_s getFDCControl() const { return _fdc_control; }
    EBSData_s getEbsData() const { return _current_ebs_data; }
    BrakeFluidPressureData_s getBrakeData() const { return _current_brake_data; }

    DriverlessMission_e getDriverlessMision() const
    {
        // return _current_dv_mission;
        return DriverlessMission_e::INESPECTION;
    }
    bool getEbsSupervisorStatus() const { return true; } //_current_ebs_data.supervisor_ok;

#if RDC_DEBUG_PRINT
    const FDCInterfaceDiagnostics_s& getDiagnostics() const { return _diagnostics; }
    DriverlessMission_e getReceivedMission() const { return _current_dv_mission; }
    unsigned long getHeartbeatTimeoutMs() const { return _max_heartbeat_timeout_ms; }
    void recordControlEnqueue(const DRIVERLESS_STATUS_AND_STARTUP_t& status);
    void recordControlCanWrite(const CAN_message_t& msg, bool accepted);
#endif

  private:
    EBSData_s _current_ebs_data{};
    BrakeFluidPressureData_s _current_brake_data{};
    DriverlessMission_e _current_dv_mission = DriverlessMission_e::OFF;
    FDCControl_s _fdc_control{};

    unsigned long _max_heartbeat_timeout_ms;
    bool _pressure_heartbeat_init_ok = false;
#if RDC_DEBUG_PRINT
    FDCInterfaceDiagnostics_s _diagnostics{};
#endif
};

using FDCInterfaceInstance = etl::singleton<FDCInterface>;

#endif
