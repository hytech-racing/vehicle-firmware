#ifndef EM_INTERFACE_HPP
#define EM_INTERFACE_HPP

/**
 * @note NOT USED BY ACU FOR HT11. This file is kept for reference.
 */

/* ETL Library */
#include <etl/singleton.h>

/* External Includes */
#include "FlexCAN_T4.h"
#include "SharedFirmwareTypes.h"
#include "ht_can.h"


struct EMData_s
{
    uint32_t prev_time_stamp_ms = 0;
    uint32_t time_since_prev_msg_ms = 0;
    volt em_voltage = 0;
    float em_current = 0;
};

class EMInterface
{
  public:
    EMInterface() = delete;

    EMInterface(uint32_t init_millis) { _em_data.prev_time_stamp_ms = init_millis; }

    void receive_EM_measurement_message(const CAN_message_t& msg, uint32_t curr_millis);

    void receive_EM_status_message(const CAN_message_t& msg, uint32_t curr_millis);

    EMData_s get_latest_data(uint32_t curr_millis);

  private:
    EMData_s _em_data;
};

using EMInterfaceInstance = etl::singleton<EMInterface>;

#endif // EMINTERFACE_H
