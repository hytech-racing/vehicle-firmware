#ifndef ACU_INTERFACE_HPP
#define ACU_INTERFACE_HPP

/* ETL Library */
#include <etl/singleton.h>

/* External Includes */
#include "CANInterface.h"
#include "SharedFirmwareTypes.h"
#include "ht_can.h"


class ACUInterface
{
  public:
    float getMinCellVoltage() const { return _min_cell_voltage; }

    void receiveACUVoltages(const CAN_message_t& can_msg);

  private:
    float _min_cell_voltage = 0;
};

using ACUInterfaceInstance = etl::singleton<ACUInterface>;

#endif /* ACU_INTERFACE_HPP */
