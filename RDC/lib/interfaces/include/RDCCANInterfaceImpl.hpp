#ifndef RDC_CAN_INTERFACE_IMPL_HPP
#define RDC_CAN_INTERFACE_IMPL_HPP

/* ETL Library */
#include <etl/delegate.h>
#include <etl/singleton.h>

/* External Includes */
#include "CANInterface.h"
#include "SharedFirmwareTypes.h"

#include <FlexCAN_T4.h>
#include <ht_can.h>

/* Local Interface Includes */
#include "DrivebrainInterface.hpp"
#include "FDCInterface.hpp"
#include "RSSInterface.hpp"

/* Globally accessible types */
constexpr size_t CAN_MSG_SIZE = sizeof(CAN_message_t);
using CANRXBuffer_t = Circular_Buffer<uint8_t, (uint32_t)16, CAN_MSG_SIZE>;
using CANTXBuffer_t = Circular_Buffer<uint8_t, (uint32_t)128, CAN_MSG_SIZE>;

/* TELEM is CAN FD, so its buffers hold CANFD_message_t (classic frames on TELEM are stored in the same type) */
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
    explicit CANInterfaces_s(DrivebrainInterface& db_int, FDCInterface& fdc_int, RSSInterface& rss_int)
        : db_interface(db_int), fdc_interface(fdc_int), rss_interface(rss_int) {};

    DrivebrainInterface& db_interface;
    FDCInterface& fdc_interface;
    RSSInterface& rss_interface;
};
using CANInterfacesInstance = etl::singleton<CANInterfaces_s>;

/**
 * @brief This struct holds the FlexCAN peripheral instances and their associated RX/TX ring buffers.
 */
struct RDCCANInterface_s
{
    explicit RDCCANInterface_s(etl::delegate<void(CANInterfaces_s&, const CAN_message_t&, unsigned long, CANInterfaceType_e)> recv_switch_func)
        : can_recv_switch(recv_switch_func)
    {
    }

    FlexCANFD_t<CAN3> TELEM_CAN; // pins 30 / 31. CAN3 is the only FD-capable controller on the Teensy 4.x
    CANFDRXBuffer_t telem_can_rx_buffer;
    CANFDTXBuffer_t telem_can_tx_buffer;

    FlexCAN_t<CAN1> DV_CAN; // pins 22 / 23
    CANRXBuffer_t dv_can_rx_buffer;
    CANTXBuffer_t dv_can_tx_buffer;

    etl::delegate<void(CANInterfaces_s&, const CAN_message_t&, unsigned long, CANInterfaceType_e)> can_recv_switch;
};
using RDCCANInterfaceInstance = etl::singleton<RDCCANInterface_s>;

namespace RDCCANInterfaceImpl
{
    void onTelemCANReceive(const CANFD_message_t& msg);

    void onDVCANReceive(const CAN_message_t& msg);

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
} // namespace RDCCANInterfaceImpl

#endif // RDC_CAN_INTERFACE_IMPL_HPP
