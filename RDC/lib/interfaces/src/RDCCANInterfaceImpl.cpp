#include "RDCCANInterfaceImpl.hpp"

void RDCCANInterfaceImpl::onTelemCANReceive(const CANFD_message_t& msg)
{
    std::array<uint8_t, CANFD_MSG_SIZE> buf;
    memmove(buf.data(), &msg, CANFD_MSG_SIZE);
    RDCCANInterfaceInstance::instance().telem_can_rx_buffer.push_back(buf.data(), CANFD_MSG_SIZE);
}

void RDCCANInterfaceImpl::onDVCANReceive(const CAN_message_t& msg)
{
    std::array<uint8_t, CAN_MSG_SIZE> buf;
    memmove(buf.data(), &msg, CAN_MSG_SIZE);
    RDCCANInterfaceInstance::instance().dv_can_rx_buffer.push_back(buf.data(), CAN_MSG_SIZE);
}

void RDCCANInterfaceImpl::recvSwitch(CANInterfaces_s& interfaces, const CAN_message_t& msg, unsigned long millis, CANInterfaceType_e interface_type)
{
    switch (msg.id)
    {
    case FDC_DRIVERLESS_MISSION_CANID:
    {
        interfaces.fdc_interface.receiveDVMission(msg, millis);
        break;
    }
    case CAR_STATES_CANID:
    {
        interfaces.db_interface.receiveVehicleState(msg, millis);
        break;
    }
    case RSS_STATUS_CANID:
    {
        interfaces.rss_interface.receiveRSSStatusCANMsg(msg, millis);
        break;
    }
    case RSS_BOOT_UP_CANID:
    {
        interfaces.rss_interface.receiveRSSBootCANmsg(msg, millis);
        break;
    }
    default:
        break;
    }
}

void RDCCANInterfaceImpl::recvTelemSwitch(CANInterfaces_s& interfaces, const CANFD_message_t& msg, unsigned long millis, CANInterfaceType_e interface_type)
{
    if (msg.id == VCF_DATA_CANID)
    {
        interfaces.fdc_interface.receiveVCFDataCANMsg(msg, millis);
        return;
    }

    CAN_message_t classic_msg;
    if (CAN_util::to_classic_msg(msg, classic_msg))
    {
        recvSwitch(interfaces, classic_msg, millis, interface_type);
    }
}

void RDCCANInterfaceImpl::sendAllCANMsgs(CANTXBuffer_t& buffer, FlexCAN_T4_Base* can_interface)
{
    CAN_message_t msg;
    while (buffer.available())
    {
        std::array<uint8_t, CAN_MSG_SIZE> buf;
        buffer.pop_front(buf.data(), CAN_MSG_SIZE);
        memmove(&msg, buf.data(), CAN_MSG_SIZE);
        can_interface->write(msg);
    }
}

void RDCCANInterfaceImpl::sendAllCANFDMsgs(CANFDTXBuffer_t& buffer, FlexCAN_T4_Base* can_interface)
{
    CANFD_message_t msg;
    while (buffer.available())
    {
        std::array<uint8_t, CANFD_MSG_SIZE> buf;
        buffer.pop_front(buf.data(), CANFD_MSG_SIZE);
        memmove(&msg, buf.data(), CANFD_MSG_SIZE);
        can_interface->write(msg);
    }
}
