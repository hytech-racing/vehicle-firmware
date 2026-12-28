#ifndef VCFCANINTERFACEIMPL_H
#define VCFCANINTERFACEIMPL_H

/* ETL Library */
#include <etl/delegate.h>
#include <etl/singleton.h>

/* External Includes */
#include "CANInterface.h"
#include "SharedFirmwareTypes.h"

#include <FlexCAN_T4.h>

/* Local Interface Includes */
#include "ACUInterface.hpp"
#include "DashboardInterface.hpp"
#include "VCFIRTempInterface.hpp"
#include "VCRInterface.hpp"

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
    explicit CANInterfaces_s(ACUInterface& acu_int, VCFIRTempInterface& ir_temp_int, DashboardInterface& dash_int, VCRInterface& vcr_int)
        : acu_interface(acu_int), ir_temp_interface(ir_temp_int), dash_interface(dash_int), vcr_interface(vcr_int) {};

    ACUInterface& acu_interface;
    VCFIRTempInterface& ir_temp_interface;
    DashboardInterface& dash_interface;
    VCRInterface& vcr_interface;
};
using CANInterfacesInstance = etl::singleton<CANInterfaces_s>;

/**
 * @brief This struct holds the FlexCAN peripheral instances and their associated RX/TX ring buffers.
 */
struct VCFCANInterface_s
{
    explicit VCFCANInterface_s(etl::delegate<void(CANInterfaces_s&, const CAN_message_t&, uint32_t, CANInterfaceType_e)> recv_switch_func)
        : can_recv_switch(recv_switch_func)
    {
    }

    FlexCANFD_t<CAN3> TELEM_CAN; // CAN3 is the only FD-capable controller on the Teensy 4.x
    CANFDRXBuffer_t telem_can_rx_buffer;
    CANFDTXBuffer_t telem_can_tx_buffer;

    FlexCAN_t<CAN2> FRONT_AUX_CAN;
    CANRXBuffer_t front_aux_can_rx_buffer;
    CANTXBuffer_t front_aux_can_tx_buffer;

    etl::delegate<void(CANInterfaces_s&, const CAN_message_t&, uint32_t, CANInterfaceType_e)> can_recv_switch;
};
using VCFCANInterfaceInstance = etl::singleton<VCFCANInterface_s>;

namespace VCFCANInterfaceImpl
{
    void on_telem_can_recv(const CANFD_message_t& msg);

    void on_front_aux_can_recv(const CAN_message_t& msg);

    /**
     * @brief Routes a decoded message to the appropriate interface based on CANID
     */
    void vcf_recv_switch(CANInterfaces_s& interfaces, const CAN_message_t& msg, uint32_t millis, CANInterfaceType_e interface_type);

    /**
     * @brief Receive switch for TELEM (CAN FD). Classic frames (<= 8 bytes) are converted to CAN_message_t and passed to
     *        vcf_recv_switch(). VCF does not receive any CAN FD frames yet, so those are ignored.
     */
    void vcf_telem_recv_switch(CANInterfaces_s& interfaces, const CANFD_message_t& msg, unsigned long millis, CANInterfaceType_e interface_type);

    void send_all_CAN_msgs(CANTXBuffer_t& buffer, FlexCAN_T4_Base* can_interface);

    void send_all_CAN_msgs(CANFDTXBuffer_t& buffer, FlexCAN_T4_Base* can_interface);
} // namespace VCFCANInterfaceImpl

#endif // VCFCANINTERFACEIMPL_H
