#include "RDC_InterfaceTasks.hpp"

#include "FirmwareVersionCAN.hpp"
#include "ht_can.h"

#include <cstdio>

void initializeAllInterfaces()
{
    Serial.begin(RDCInterfaces::SERIAL_BAUDRATE);
    DrivebrainInterfaceInstance::create();
    FDCInterfaceInstance::create(sys_time::hal_millis(), RDCInterfaces::EBS_HEARTBEAT_TIMEOUT_MS);
    RSSInterfaceInstance::create(RDCInterfaces::RSS_NODE_ID);
    CANInterfacesInstance::create(DrivebrainInterfaceInstance::instance(), FDCInterfaceInstance::instance(), RSSInterfaceInstance::instance());

    RDCCANInterfaceInstance::create(
        etl::delegate<void(CANInterfaces_s&, const CAN_message_t&, unsigned long, CANInterfaceType_e)>::create<RDCCANInterfaceImpl::recvSwitch>());

    // TELEM (CAN FD) MUST be set up first: setBaudRate(CANFD_timings_t) sets the CAN clock for every FlexCAN controller.
    CANFD_timings_t telem_timings;
    telem_timings.clock = CLK_80MHz;
    telem_timings.baudrate = RDCConstants::TELEM_CAN_BAUDRATE;
    telem_timings.baudrateFD = RDCConstants::TELEM_CAN_FD_DATA_BAUDRATE;
    telem_timings.propdelay = RDCConstants::TELEM_CAN_FD_PROPDELAY_NS;
    telem_timings.bus_length = RDCConstants::TELEM_CAN_FD_BUS_LENGTH_M;
    telem_timings.sample = RDCConstants::TELEM_CAN_FD_SAMPLE_POINT_PERCENT;
    if (!handle_CANFD_setup(RDCCANInterfaceInstance::instance().TELEM_CAN, telem_timings, &RDCCANInterfaceImpl::onTelemCANReceive))
    {
        Serial.println("TELEM CAN FD setup failed: no valid bit timing for the selected clock");
    }
    handle_CAN_setup(RDCCANInterfaceInstance::instance().DV_CAN, RDCConstants::DV_CAN_BAUDRATE, &RDCCANInterfaceImpl::onDVCANReceive);

    // ADC Setup
    ADCInterfaceParams_s adc_params = {
        .pinouts =
            {.ebs_ctrl_ext_pin = PinAssignments::EBS_CTRL_EXT_PIN,
             .ebs_supply_rss_ext_pin = PinAssignments::EBS_SUPPLY_RSS_EXT_PIN,
             .ebs_supply_out_pin = PinAssignments::EBS_SUPPLY_OUT_PIN,
             .shdn_l_pin = PinAssignments::SHDN_L_PIN,
             .shdn_n_pin = PinAssignments::SHDN_N_PIN,
             .ds_shdn_m_pin = PinAssignments::DS_SHDN_M_PIN,
             .dsms_active_ext_pin = PinAssignments::DSMS_ACTIVE_EXT_PIN,
             .shdn_ds_ok_pin = PinAssignments::SHDN_DS_OK_PIN,
             .shdn_m_pin = PinAssignments::SHDN_M_PIN,

             .strain_gauge_1_pin = PinAssignments::STRAIN_GAUGE_1_PIN,
             .strain_gauge_2_pin = PinAssignments::STRAIN_GAUGE_2_PIN,
             .strain_gauge_3_pin = PinAssignments::STRAIN_GAUGE_3_PIN,
             .strain_gauge_4_pin = PinAssignments::STRAIN_GAUGE_4_PIN,
             .strain_gauge_5_pin = PinAssignments::STRAIN_GAUGE_5_PIN},

        .channels =
            {.ebs_ctrl_ext_channel = 0,
             .ebs_supply_rss_ext_channel = 1,
             .ebs_supply_out_channel = 2,
             .shdn_l_channel = 3,
             .shdn_n_channel = 4,
             .ds_shdn_m_channel = 5,
             .dsms_active_ext_channel = 6,
             .shdn_ds_ok_channel = 7,
             .shdn_m_channel = 8,

             .strain_gauge_1_channel = 9,
             .strain_gauge_2_channel = 10,
             .strain_gauge_3_channel = 11,
             .strain_gauge_4_channel = 12,
             .strain_gauge_5_channel = 13},

        .scales =
            {.ebs_ctrl_ext_scale = 1.0f,
             .ebs_supply_rss_ext_scale = 1.0f,
             .ebs_supply_out_scale = 1.0f,
             .shdn_l_scale = 1.0f,
             .shdn_n_scale = 1.0f,
             .ds_shdn_m_scale = 1.0f,
             .dsms_active_ext_scale = 1.0f,
             .shdn_ds_ok_scale = 1.0f,
             .shdn_m_scale = 1.0f,

             .strain_gauge_1_scale = 1.0f,
             .strain_gauge_2_scale = 1.0f,
             .strain_gauge_3_scale = 1.0f,
             .strain_gauge_4_scale = 1.0f,
             .strain_gauge_5_scale = 1.0f},

        .offsets = {
            .ebs_ctrl_ext_offset = 0.0f,
            .ebs_supply_rss_ext_offset = 0.0f,
            .ebs_supply_out_offset = 0.0f,
            .shdn_l_offset = 0.0f,
            .shdn_n_offset = 0.0f,
            .ds_shdn_m_offset = 0.0f,
            .dsms_active_ext_offset = 0.0f,
            .shdn_ds_ok_offset = 0.0f,
            .shdn_m_offset = 0.0f,

            .strain_gauge_1_offset = 0.0,
            .strain_gauge_2_offset = 0.0,
            .strain_gauge_3_offset = 0.0,
            .strain_gauge_4_offset = 0.0,
            .strain_gauge_5_offset = 0.0}};
    ADCInterfaceInstance::create(adc_params);
}

HT_TASK::TaskResponse clearCANBuffersTask(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info)
{
    RDCCANInterfaceImpl::sendAllCANFDMsgs(RDCCANInterfaceInstance::instance().telem_can_tx_buffer, &RDCCANInterfaceInstance::instance().TELEM_CAN);
    RDCCANInterfaceImpl::sendAllCANMsgs(RDCCANInterfaceInstance::instance().dv_can_tx_buffer, &RDCCANInterfaceInstance::instance().DV_CAN);
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse enqueueDriverlessStatusCANTask(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info)
{
    DRIVERLESS_STATUS_AND_STARTUP_t dv_status;
    dv_status.continue_toggle_supervisor = FDCInterfaceInstance::instance().getFDCControl().toggle_watchdog;
    switch (FDCInterfaceInstance::instance().getFDCControl().activate_ebs_solenoid_id)
    {
    case 1:
    {
        dv_status.activate_ebs_solenoid_1 = true;
        dv_status.activate_ebs_solenoid_2 = false;
        break;
    }
    case 2:
    {
        dv_status.activate_ebs_solenoid_1 = false;
        dv_status.activate_ebs_solenoid_2 = true;
        break;
    }
    default:
        dv_status.activate_ebs_solenoid_1 = false;
        dv_status.activate_ebs_solenoid_2 = false;
        break;
    }
    dv_status.driverless_state = static_cast<uint8_t>(DriverlessStateMachineInstance::instance().getState());
    CAN_util::enqueue_msg(&dv_status, &Pack_DRIVERLESS_STATUS_AND_STARTUP_ht_can, RDCCANInterfaceInstance::instance().telem_can_tx_buffer);
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse enqueueRSSOperatingModeCANTask(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info)
{
    // create blank msg
    SET_OPERATING_MODE_t set_operating_mode_msg;
    set_operating_mode_msg.requested_state = OPERATIONAL_MODE_STATE;
    set_operating_mode_msg.target_node = RSSInterfaceInstance::instance().getNodeID();

    // pack and enqueue msg
    CAN_util::enqueue_msg(&set_operating_mode_msg, &Pack_SET_OPERATING_MODE_ht_can, RDCCANInterfaceInstance::instance().dv_can_tx_buffer);
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse enqueueStrainGaugeDataCANTask(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info)
{
    STRAIN_GAUGES_REAR_t msg;
    // msg.F_LowerForeAA_R_ro = HT_CAN_F_LowerForeAA_R_ro_toS(ADCInterfaceInstance::instance().getStrainGauge1().conversion);
    // msg.F_LowerAftAA_R_ro = HT_CAN_F_LowerAftAA_R_ro_toS(ADCInterfaceInstance::instance().getStrainGauge2().conversion);
    // msg.F_UpperForeAA_R_ro = HT_CAN_F_UpperForeAA_R_ro_toS(ADCInterfaceInstance::instance().getStrainGauge3().conversion);
    // msg.F_UpperAftAA_R_ro = HT_CAN_F_UpperAftAA_R_ro_toS(ADCInterfaceInstance::instance().getStrainGauge4().conversion);
    // msg.F_ToeRod_R_ro = HT_CAN_F_ToeRod_R_ro_toS(ADCInterfaceInstance::instance().getStrainGauge5().conversion);

    msg.F_LowerForeAA_R = ADCInterfaceInstance::instance().getStrainGauge1().raw;
    msg.F_LowerAftAA_R = ADCInterfaceInstance::instance().getStrainGauge2().raw;
    msg.F_UpperForeAA_R = ADCInterfaceInstance::instance().getStrainGauge3().raw;
    msg.F_UpperAftAA_R = ADCInterfaceInstance::instance().getStrainGauge4().raw;
    msg.F_ToeRod_R = ADCInterfaceInstance::instance().getStrainGauge5().raw;

    CAN_util::enqueue_msg(&msg, &Pack_STRAIN_GAUGES_REAR_ht_can, RDCCANInterfaceInstance::instance().telem_can_tx_buffer);

    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse enqueueFirmwareVersionCANTask(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info)
{
    RDC_FW_VERSION_t fw_version_msg = FirmwareVersionCAN::makeFirmwareVersionMsg<RDC_FW_VERSION_t>();
    CAN_util::enqueue_msg(&fw_version_msg, &Pack_RDC_FW_VERSION_ht_can, RDCCANInterfaceInstance::instance().telem_can_tx_buffer);
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse sampleCANTask(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info)
{
    process_ring_buffer_FD(
        RDCCANInterfaceInstance::instance().telem_can_rx_buffer,
        CANInterfacesInstance::instance(),
        sys_time::hal_millis(),
        etl::delegate<void(CANInterfaces_s&, const CANFD_message_t&, unsigned long, CANInterfaceType_e)>::create<RDCCANInterfaceImpl::recvTelemSwitch>(),
        CANInterfaceType_e::TELEM);
    process_ring_buffer(
        RDCCANInterfaceInstance::instance().dv_can_rx_buffer,
        CANInterfacesInstance::instance(),
        sys_time::hal_millis(),
        RDCCANInterfaceInstance::instance().can_recv_switch,
        CANInterfaceType_e::DV);
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse readADCTask(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info)
{
    ADCInterfaceInstance::instance().tick();
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse debugPrint(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info)
{
    // auto& adc = ADCInterfaceInstance::instance();
    // const auto& sg1 = adc.getStrainGauge1();
    // const auto& sg2 = adc.getStrainGauge2();
    // const auto& sg3 = adc.getStrainGauge3();
    // const auto& sg4 = adc.getStrainGauge4();
    // const auto& sg5 = adc.getStrainGauge5();
    //
    // // Fixed widths. Tabs slip once a name is longer than one tab stop, so shdn_ds_ok and shdn_m had no number under them.
    // char line[160];
    // Serial.println();
    // std::snprintf(
    //     line,
    //     sizeof(line),
    //     "%-8s %-7s %-7s %-6s %-6s %-9s %-4s %-10s %-6s",
    //     "ebs_ctrl",
    //     "ebs_rss",
    //     "ebs_out",
    //     "shdn_l",
    //     "shdn_n",
    //     "ds_shdn_m",
    //     "dsms",
    //     "shdn_ds_ok",
    //     "shdn_m");
    // Serial.println(line);
    // std::snprintf(
    //     line,
    //     sizeof(line),
    //     "%-8d %-7d %-7d %-6d %-6d %-9d %-4d %-10d %-6d",
    //     adc.getEBSCtrlExt(),
    //     adc.getEBSSupplyRssExt(),
    //     adc.getEBSSupplyOut(),
    //     adc.getShdnL(),
    //     adc.getShdnN(),
    //     adc.getDsShdnM(),
    //     adc.getDsmsActiveExt(),
    //     adc.getShdnDsOk(),
    //     adc.getShdnM());
    // Serial.println(line);
    //
    // std::snprintf(line, sizeof(line), "%-8s %-8s %-8s %-8s %-8s", "sg1", "sg2", "sg3", "sg4", "sg5");
    // Serial.println(line);
    // std::snprintf(line, sizeof(line), "%-8d %-8d %-8d %-8d %-8d", sg1.raw, sg2.raw, sg3.raw, sg4.raw, sg5.raw);
    // Serial.println(line);
    // std::snprintf(line, sizeof(line), "%-8.2f %-8.2f %-8.2f %-8.2f %-8.2f", sg1.conversion, sg2.conversion, sg3.conversion, sg4.conversion, sg5.conversion);
    // Serial.println(line);

    // Serial.println();
    // Serial.print("Lower Fore AA: ");
    // Serial.println(ADCInterfaceInstance::instance().getStrainGauge1().raw);
    // Serial.print("Lower Aft AA: ");
    // Serial.println(ADCInterfaceInstance::instance().getStrainGauge2().raw);
    // Serial.print("Upper Fore AA: ");
    // Serial.println(ADCInterfaceInstance::instance().getStrainGauge3().raw);
    // Serial.print("Upper Aft AA: ");
    // Serial.println(ADCInterfaceInstance::instance().getStrainGauge4().raw);
    // Serial.print("Toe Rod: ");
    // Serial.println(ADCInterfaceInstance::instance().getStrainGauge5().raw);

    return HT_TASK::TaskResponse::YIELD;
}
