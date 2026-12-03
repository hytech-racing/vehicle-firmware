#include "ACUCANInterfaceImpl.hpp"


void ACUCANInterfaceImpl::on_ccu_can_receive(const CAN_message_t& msg)
{
    std::array<uint8_t, CAN_MSG_SIZE> buf;
    memmove(buf.data(), &msg, CAN_MSG_SIZE);
    ACUCANInterfaceInstance::instance().ccu_can_rx_buffer.push_back(buf.data(), CAN_MSG_SIZE);
}

void ACUCANInterfaceImpl::on_dv_can_receive(const CAN_message_t& msg)
{
    std::array<uint8_t, CAN_MSG_SIZE> buf;
    memmove(buf.data(), &msg, CAN_MSG_SIZE);
    ACUCANInterfaceInstance::instance().dv_can_rx_buffer.push_back(buf.data(), CAN_MSG_SIZE);
}

void ACUCANInterfaceImpl::acu_recv_switch(CANInterfaces_s& interfaces, const CAN_message_t& msg, uint32_t millis, CANInterfaceType_e interface_type)
{
    switch (msg.id)
    {
    case CCU_STATUS_CANID:
    {
        interfaces.ccu_interface.receive_CCU_status_message(msg, millis);
        break;
    }
    /* IMD (iso175, DV_CAN). IDs come from the HT_CAN release with the IMD_* messages */
    case IMD_INFO_GENERAL_CANID:
    {
        interfaces.imd_interface.receiveInfoGeneralCANMsg(msg, millis);
        break;
    }
    case IMD_INFO_ISOLATION_DETAIL_CANID:
    {
        interfaces.imd_interface.receiveInfoIsolationDetailCANMsg(msg, millis);
        break;
    }
    case IMD_INFO_VOLTAGE_CANID:
    {
        interfaces.imd_interface.receiveInfoVoltageCANMsg(msg, millis);
        break;
    }
    case IMD_INFO_IT_SYSTEM_CANID:
    {
        interfaces.imd_interface.receiveInfoITSystemCANMsg(msg, millis);
        break;
    }
    case IMD_RESPONSE_CANID:
    {
        interfaces.imd_interface.receiveRequestResponseCANMsg(msg, millis);
        break;
    }
    default:
    {
        break;
    }
    }
}

void ACUCANInterfaceImpl::send_all_CAN_msgs(CANTXBuffer_t& buffer, FlexCAN_T4_Base* can_interface)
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
