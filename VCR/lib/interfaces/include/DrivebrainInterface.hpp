#ifndef DRIVEBRAIN_INTERFACE_HPP
#define DRIVEBRAIN_INTERFACE_HPP

/* ETL Library */
#include <etl/singleton.h>

/* External Includes */
#include "CANInterface.h"
#include "ProtobufMsgInterface.h"
#include "SharedFirmwareTypes.h"
#include "ht_can.h"
#include "hytech_msgs.pb.h"

#include <FlexCAN_T4.h>
#include <IPAddress.h>
#include <QNEthernet.h>
#include <cstdint>

/* Local Interface Includes */
#include "ADCInterface.hpp"


class DrivebrainInterface
{
  public:
    DrivebrainInterface() = default;

    void receive_drivebrain_speed_command_telem(const CAN_message_t& msg, unsigned long curr_millis);

    void receive_drivebrain_torque_lim_command_telem(const CAN_message_t& msg, unsigned long curr_millis);

    void receive_drivebrain_speed_command_auxillary(const CAN_message_t& msg, unsigned long curr_millis);

    void receive_drivebrain_torque_lim_command_auxillary(const CAN_message_t& msg, unsigned long curr_millis);

    void handle_enqueue_suspension_CAN_data(const ADCInterface& adc_instance);

    void handle_enqueue_coolant_temp_CAN_data(const ADCInterface& adc_instance);


    StampedDrivetrainCommand_s get_latest_telem_drivebrain_command();

    StampedDrivetrainCommand_s get_latest_auxillary_drivebrain_command();

  private:
    StampedDrivetrainCommand_s _latest_drivebrain_command_telem = {};
    StampedDrivetrainCommand_s _latest_drivebrain_command_auxillary = {};
};

using DrivebrainInterfaceInstance = etl::singleton<DrivebrainInterface>;

#endif // DRIVEBRAININTERFACE_H
