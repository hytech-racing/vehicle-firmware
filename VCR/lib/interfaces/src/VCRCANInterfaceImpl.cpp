#include "VCRCANInterfaceImpl.hpp"


void VCRCANInterfaceImpl::onRearAuxCANReceive(const CAN_message_t& msg)
{
    std::array<uint8_t, CAN_MSG_SIZE> buf;
    memmove(buf.data(), &msg, sizeof(msg));
    VCRCANInterfaceInstance::instance().rear_aux_can_rx_buffer.push_back(buf.data(), sizeof(CAN_message_t));
}

void VCRCANInterfaceImpl::onInverterCANReceive(const CAN_message_t& msg)
{
    std::array<uint8_t, CAN_MSG_SIZE> buf;
    memmove(buf.data(), &msg, sizeof(msg));
    VCRCANInterfaceInstance::instance().inverter_can_rx_buffer.push_back(buf.data(), sizeof(CAN_message_t));
}

void VCRCANInterfaceImpl::onTelemCANReceive(const CANFD_message_t& msg)
{
    std::array<uint8_t, CANFD_MSG_SIZE> buf;
    memmove(buf.data(), &msg, CANFD_MSG_SIZE);
    VCRCANInterfaceInstance::instance().telem_can_rx_buffer.push_back(buf.data(), CANFD_MSG_SIZE);
}

void VCRCANInterfaceImpl::recvSwitch(CANInterfaces_s& interfaces, const CAN_message_t& msg, unsigned long millis, CANInterfaceType_e interface_type)
{
    switch (msg.id)
    {
    case ACU_OK_CANID:
    {
        interfaces.acu_interface.receive_acu_ok_message(msg, millis);
        break;
    }
    case EM_MEASUREMENT_CANID:
    {
        interfaces.acu_interface.receive_em_measurement(msg, millis);
        break;
    }
    case DRIVEBRAIN_TORQUE_LIM_INPUT_CANID:
    {
        if (interface_type == CANInterfaceType_e::RAUX)
        {
            interfaces.db_interface.receive_drivebrain_torque_lim_command_auxillary(msg, millis);
        }
        else if (interface_type == CANInterfaceType_e::TELEM)
        {
            interfaces.db_interface.receive_drivebrain_torque_lim_command_telem(msg, millis);
        }
        break;
    }
    case DRIVEBRAIN_SPEED_SET_INPUT_CANID:
    {
        if (interface_type == CANInterfaceType_e::RAUX)
        {
            interfaces.db_interface.receive_drivebrain_speed_command_auxillary(msg, millis);
        }
        else if (interface_type == CANInterfaceType_e::TELEM)
        {
            interfaces.db_interface.receive_drivebrain_speed_command_telem(msg, millis);
        }
        interfaces.db_interface.receive_drivebrain_speed_command_telem(msg, millis);
        break;
    }

        // Front Left Inverter
        {
        case INV1_STATUS_CANID:
        {
            interfaces.fl_inverter_interface.receive_INV_STATUS(msg, millis);
            break;
        }
        case INV1_TEMPS_CANID:
        {
            interfaces.fl_inverter_interface.receive_INV_TEMPS(msg, millis);
            break;
        }
        case INV1_DYNAMICS_CANID:
        {
            interfaces.fl_inverter_interface.receive_INV_DYNAMICS(msg, millis);
            break;
        }
        case INV1_POWER_CANID:
        {
            interfaces.fl_inverter_interface.receive_INV_POWER(msg, millis);
            break;
        }
        case INV1_FEEDBACK_CANID:
        {
            interfaces.fl_inverter_interface.receive_INV_FEEDBACK(msg, millis);
            break;
        }
        }

        // Front right inverter
        {
        case INV2_STATUS_CANID:
        {
            interfaces.fr_inverter_interface.receive_INV_STATUS(msg, millis);
            break;
        }
        case INV2_TEMPS_CANID:
        {
            interfaces.fr_inverter_interface.receive_INV_TEMPS(msg, millis);
            break;
        }
        case INV2_DYNAMICS_CANID:
        {
            interfaces.fr_inverter_interface.receive_INV_DYNAMICS(msg, millis);
            break;
        }
        case INV2_POWER_CANID:
        {
            interfaces.fr_inverter_interface.receive_INV_POWER(msg, millis);
            break;
        }
        case INV2_FEEDBACK_CANID:
        {
            interfaces.fr_inverter_interface.receive_INV_FEEDBACK(msg, millis);
            break;
        }
        }

        // Rear left inverter
        {
        case INV3_STATUS_CANID:
        {
            interfaces.rl_inverter_interface.receive_INV_STATUS(msg, millis);
            break;
        }
        case INV3_TEMPS_CANID:
        {
            interfaces.rl_inverter_interface.receive_INV_TEMPS(msg, millis);
            break;
        }
        case INV3_DYNAMICS_CANID:
        {
            interfaces.rl_inverter_interface.receive_INV_DYNAMICS(msg, millis);
            break;
        }
        case INV3_POWER_CANID:
        {
            interfaces.rl_inverter_interface.receive_INV_POWER(msg, millis);
            break;
        }
        case INV3_FEEDBACK_CANID:
        {
            interfaces.rl_inverter_interface.receive_INV_FEEDBACK(msg, millis);
            break;
        }
        }

        // Rear right inverter
        {
        case INV4_STATUS_CANID:
        {
            interfaces.rr_inverter_interface.receive_INV_STATUS(msg, millis);
            break;
        }
        case INV4_TEMPS_CANID:
        {
            interfaces.rr_inverter_interface.receive_INV_TEMPS(msg, millis);
            break;
        }
        case INV4_DYNAMICS_CANID:
        {
            interfaces.rr_inverter_interface.receive_INV_DYNAMICS(msg, millis);
            break;
        }
        case INV4_POWER_CANID:
        {
            interfaces.rr_inverter_interface.receive_INV_POWER(msg, millis);
            break;
        }
        case INV4_FEEDBACK_CANID:
        {
            interfaces.rr_inverter_interface.receive_INV_FEEDBACK(msg, millis);
            break;
        }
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

    case RL_IR_TEMP_CH1_CH4_CANID:
    case RL_IR_TEMP_CH5_CH8_CANID:
    case RL_IR_TEMP_CH9_CH12_CANID:
    case RL_IR_TEMP_CH13_CH16_CANID:
    case RR_IR_TEMP_CH1_CH4_CANID:
    case RR_IR_TEMP_CH5_CH8_CANID:
    case RR_IR_TEMP_CH9_CH12_CANID:
    case RR_IR_TEMP_CH13_CH16_CANID:
    {
        interfaces.ir_temp_interface.receiveIRTempData(msg, millis);
        break;
    }
    // RR is the brake sensor version, which also sends its package temperature on base + 4
    case RR_IR_TEMP_SENSOR_TEMP_CANID:
    {
        interfaces.ir_temp_interface.receiveBrakeSensorTempData(msg, IRTempSensor_e::RIGHT, millis);
        break;
    }
    case FL_TTPMS_1_CANID:
    case FL_TTPMS_2_CANID:
    case FL_TTPMS_3_CANID:
    case FL_TTPMS_4_CANID:
    case FL_TTPMS_5_CANID:
    case FL_TTPMS_6_CANID:
    case FR_TTPMS_1_CANID:
    case FR_TTPMS_2_CANID:
    case FR_TTPMS_3_CANID:
    case FR_TTPMS_4_CANID:
    case FR_TTPMS_5_CANID:
    case FR_TTPMS_6_CANID:
    case RL_TTPMS_1_CANID:
    case RL_TTPMS_2_CANID:
    case RL_TTPMS_3_CANID:
    case RL_TTPMS_4_CANID:
    case RL_TTPMS_5_CANID:
    case RL_TTPMS_6_CANID:
    case RR_TTPMS_1_CANID:
    case RR_TTPMS_2_CANID:
    case RR_TTPMS_3_CANID:
    case RR_TTPMS_4_CANID:
    case RR_TTPMS_5_CANID:
    case RR_TTPMS_6_CANID:
    {
        interfaces.ttpms_interface.receiveTTPMSData(msg, millis);
        break;
    }
    default:
    {
        break;
    }
    }
}

void VCRCANInterfaceImpl::sendAllCANMsgs(CANTXBuffer_t& buffer, FlexCAN_T4_Base* can_interface)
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

void VCRCANInterfaceImpl::recvTelemSwitch(CANInterfaces_s& interfaces, const CANFD_message_t& msg, unsigned long millis, CANInterfaceType_e interface_type)
{
    if (msg.id == VCF_DATA_CANID)
    {
        interfaces.vcf_interface.receiveVCFDataCANMsg(msg, millis);

        // Forward the EBS and brake pressures to RDC as soon as they arrive, so RDC's own heartbeat still sees VCF going stale.
        interfaces.rdc_interface.enqueueEBSDataCANMsg(interfaces.vcf_interface.getEBSData());
        interfaces.rdc_interface.enqueueBrakePressureCANMsg(interfaces.vcf_interface.getBrakePressureData());
        return;
    }

    CAN_message_t classic_msg;
    if (CAN_util::to_classic_msg(msg, classic_msg))
    {
        recvSwitch(interfaces, classic_msg, millis, interface_type);
    }
}

void VCRCANInterfaceImpl::sendAllCANFDMsgs(CANFDTXBuffer_t& buffer, FlexCAN_T4_Base* can_interface)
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
