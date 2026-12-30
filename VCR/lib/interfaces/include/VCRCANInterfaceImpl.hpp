#ifndef VCR_CAN_INTERFACE_IMPL_HPP
#define VCR_CAN_INTERFACE_IMPL_HPP

/* ETL Library */
#include <etl/delegate.h>
#include <etl/singleton.h>

/* External Includes */
#include "CANInterface.h"
#include "SharedFirmwareTypes.h"

#include <FlexCAN_T4.h>

/* Local Interface Includes */
#include "ACUInterface.hpp"
#include "DrivebrainInterface.hpp"
#include "InverterInterface.hpp"
#include "RDCInterface.hpp"
#include "RSSInterface.hpp"
#include "TTPMSInterface.hpp"
#include "VCFInterface.hpp"
#include "VCRIRTempInterface.hpp"

/* Globally accessible types */
constexpr size_t CAN_MSG_SIZE = sizeof(CAN_message_t);
using CANRXBuffer_t = Circular_Buffer<uint8_t, (uint32_t)16, CAN_MSG_SIZE>;
using CANTXBuffer_t = Circular_Buffer<uint8_t, (uint32_t)128, CAN_MSG_SIZE>;


constexpr size_t CANFD_MSG_SIZE = sizeof(CANFD_message_t);
using CANFDRXBuffer_t = Circular_Buffer<uint8_t, (uint32_t)16, CANFD_MSG_SIZE>;
using CANFDTXBuffer_t = Circular_Buffer<uint8_t, (uint32_t)128, CANFD_MSG_SIZE>;

template <CAN_DEV_TABLE CAN_DEV>
using FlexCAN_t = FlexCAN_T4<CAN_DEV, RX_SIZE_256, TX_SIZE_16>;

template <CAN_DEV_TABLE CAN_DEV>
using FlexCANFD_t = FlexCAN_T4FD<CAN_DEV, RX_SIZE_256, TX_SIZE_16>;


/**
 * @brief This struct holds references to the interface objects that use decoded CAN messages. References only!
 */
struct CANInterfaces_s
{
    explicit CANInterfaces_s(
        ACUInterface& acu_int,
        DrivebrainInterface& db_int,
        InverterInterface& fl_inv_int,
        InverterInterface& fr_inv_int,
        InverterInterface& rl_inv_int,
        InverterInterface& rr_inv_int,
        VCFInterface& vcf_int,
        RSSInterface& rss_int,
        TTPMSInterface& ttpms_int,
        VCRIRTempInterface& ir_temp_int,
        RDCInterface& rdc_int)
        : acu_interface(acu_int),
          db_interface(db_int),
          fl_inverter_interface(fl_inv_int),
          fr_inverter_interface(fr_inv_int),
          rl_inverter_interface(rl_inv_int),
          rr_inverter_interface(rr_inv_int),
          vcf_interface(vcf_int),
          rss_interface(rss_int),
          ttpms_interface(ttpms_int),
          ir_temp_interface(ir_temp_int),
          rdc_interface(rdc_int) {};

    ACUInterface& acu_interface;
    DrivebrainInterface& db_interface;
    InverterInterface& fl_inverter_interface;
    InverterInterface& fr_inverter_interface;
    InverterInterface& rl_inverter_interface;
    InverterInterface& rr_inverter_interface;
    VCFInterface& vcf_interface;
    RSSInterface& rss_interface;
    TTPMSInterface& ttpms_interface;
    VCRIRTempInterface& ir_temp_interface;
    RDCInterface& rdc_interface;
};
using CANInterfacesInstance = etl::singleton<CANInterfaces_s>;

struct VCRCANInterface_s
{
    explicit VCRCANInterface_s(etl::delegate<void(CANInterfaces_s&, const CAN_message_t&, unsigned long, CANInterfaceType_e)> recv_switch_func)
        : can_recv_switch(recv_switch_func)
    {
    }

    FlexCANFD_t<CAN3> TELEM_CAN;
    CANFDRXBuffer_t telem_can_rx_buffer;
    CANFDTXBuffer_t telem_can_tx_buffer;

    FlexCAN_t<CAN1> REAR_AUX_CAN;
    CANRXBuffer_t rear_aux_can_rx_buffer;
    CANTXBuffer_t rear_aux_can_tx_buffer;

    FlexCAN_t<CAN2> INVERTER_CAN;
    CANRXBuffer_t inverter_can_rx_buffer;
    CANTXBuffer_t inverter_can_tx_buffer;


    etl::delegate<void(CANInterfaces_s&, const CAN_message_t&, uint32_t, CANInterfaceType_e)> can_recv_switch;
};
using VCRCANInterfaceInstance = etl::singleton<VCRCANInterface_s>;

namespace VCRCANInterfaceImpl
{
    void onRearAuxCANReceive(const CAN_message_t& msg);

    void onInverterCANReceive(const CAN_message_t& msg);

    void onTelemCANReceive(const CANFD_message_t& msg);

    /**
     * @brief Routes a decoded classic CAN message to the appropriate interface based on CANID
     */
    void recvSwitch(CANInterfaces_s& interfaces, const CAN_message_t& msg, unsigned long millis, CANInterfaceType_e interface_type);

    /**
     * @brief Receive switch for TELEM (CAN FD). CAN FD frames (VCF_DATA) are decoded here, classic frames (<= 8 bytes) are
     *        converted to CAN_message_t and passed to recvSwitch().
     */
    void recvTelemSwitch(CANInterfaces_s& interfaces, const CANFD_message_t& msg, unsigned long millis, CANInterfaceType_e interface_type);

    void sendAllCANMsgs(CANTXBuffer_t& buffer, FlexCAN_T4_Base* can_interface);

    void sendAllCANFDMsgs(CANFDTXBuffer_t& buffer, FlexCAN_T4_Base* can_interface);
}; // namespace VCRCANInterfaceImpl

#endif // VCR_CAN_INTERFACE_IMPL_HPP
