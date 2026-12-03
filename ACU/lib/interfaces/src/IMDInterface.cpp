#include "IMDInterface.hpp"

#include "ACUCANInterfaceImpl.hpp"


namespace
{
    /* GET indices that also need the PGN selector in Data1 (J1939 spec 2.3) */
    constexpr uint8_t GET_INTERFACE_PGN = 0x76;
    constexpr uint8_t GET_INTERFACE_CYCLE_TIME = 0x78;

    /* PGN_Info PGNs are 0xFF00 | IMDInfoPGN_e (1.3, 1.4.1): DeviceInfo 0xFF00, General 0xFF01, ... */
    constexpr uint32_t PGN_INFO_BASE = 0xFF00;

    /**
     * @return the CAN ID of the message a Read PGN Info request makes the IMD send, or 0 for DeviceInfo
     *         (sent as a multi-packet broadcast, which this interface does not decode)
     */
    uint32_t infoCANId(IMDInfoPGN_e info_pgn)
    {
        switch (info_pgn)
        {
            case IMDInfoPGN_e::INFO_GENERAL:
                return IMD_INFO_GENERAL_CANID;
            case IMDInfoPGN_e::INFO_ISOLATION_DETAIL:
                return IMD_INFO_ISOLATION_DETAIL_CANID;
            case IMDInfoPGN_e::INFO_VOLTAGE:
                return IMD_INFO_VOLTAGE_CANID;
            case IMDInfoPGN_e::INFO_IT_SYSTEM:
                return IMD_INFO_IT_SYSTEM_CANID;
            case IMDInfoPGN_e::DEVICE_INFO:
            default:
                return 0;
        }
    }
} // namespace


/* ---------- Receive ---------- */

void IMDInterface::receiveInfoGeneralCANMsg(const CAN_message_t& msg, uint32_t curr_millis)
{
    IMD_INFO_GENERAL_t imd_msg;
    Unpack_IMD_INFO_GENERAL_ht_can(&imd_msg, &msg.buf[0], msg.len);

    IMDInfoGeneral_s& general = _data.general;
    general.isolation_resistance_corrected_kohm = imd_msg.imd_r_iso_corrected;
    general.isolation_status = static_cast<IMDIsolationStatus_e>(imd_msg.imd_r_iso_status);
    general.measurement_counter = imd_msg.imd_iso_meas_counter;
    general.device_activity = static_cast<IMDDeviceActivity_e>(imd_msg.imd_device_activity);

    IMDAlarms_s& alarms = general.alarms;
    alarms.device_error = imd_msg.imd_device_error;
    alarms.hv_positive_connection_failure = imd_msg.imd_hv_pos_conn_failure;
    alarms.hv_negative_connection_failure = imd_msg.imd_hv_neg_conn_failure;
    alarms.earth_connection_failure = imd_msg.imd_earth_conn_failure;
    alarms.isolation_alarm = imd_msg.imd_iso_alarm;
    alarms.isolation_warning = imd_msg.imd_iso_warning;
    alarms.isolation_outdated = imd_msg.imd_iso_outdated;
    alarms.unbalance_alarm = imd_msg.imd_unbalance_alarm;
    alarms.undervoltage_alarm = imd_msg.imd_undervoltage_alarm;
    alarms.unsafe_to_start = imd_msg.imd_unsafe_to_start;
    alarms.earthlift_open = imd_msg.imd_earthlift_open;

    general.last_recv_ms = curr_millis;
    general.received = true;

    _completeInfoRequest(msg.id);
}

void IMDInterface::receiveInfoIsolationDetailCANMsg(const CAN_message_t& msg, uint32_t curr_millis)
{
    IMD_INFO_ISOLATION_DETAIL_t imd_msg;
    Unpack_IMD_INFO_ISOLATION_DETAIL_ht_can(&imd_msg, &msg.buf[0], msg.len);

    IMDInfoIsolationDetail_s& detail = _data.isolation_detail;
    detail.isolation_resistance_negative_kohm = imd_msg.imd_r_iso_neg;
    detail.isolation_resistance_positive_kohm = imd_msg.imd_r_iso_pos;
    detail.isolation_resistance_original_kohm = imd_msg.imd_r_iso_original;
    detail.measurement_counter = imd_msg.imd_iso_detail_meas_counter;
    detail.quality_percent = imd_msg.imd_iso_quality;
    detail.last_recv_ms = curr_millis;
    detail.received = true;

    _completeInfoRequest(msg.id);
}

void IMDInterface::receiveInfoVoltageCANMsg(const CAN_message_t& msg, uint32_t curr_millis)
{
    IMD_INFO_VOLTAGE_t imd_msg;
    Unpack_IMD_INFO_VOLTAGE_ht_can(&imd_msg, &msg.buf[0], msg.len);

    // Check the raw value for SNV (65535) before converting to volts
    IMDInfoVoltage_s& voltage = _data.voltage;
    voltage.is_hv_system_voltage_reading_valid = (imd_msg.imd_hv_system_voltage_ro != imd_interface_defaults::SIGNAL_NOT_VALID_WORD);
    voltage.is_hv_negative_to_earth_voltage_reading_valid = (imd_msg.imd_hv_neg_to_earth_voltage_ro != imd_interface_defaults::SIGNAL_NOT_VALID_WORD);
    voltage.is_hv_positive_to_earth_voltage_reading_valid = (imd_msg.imd_hv_pos_to_earth_voltage_ro != imd_interface_defaults::SIGNAL_NOT_VALID_WORD);
    voltage.hv_system = voltage.is_hv_system_voltage_reading_valid ? HT_CAN_imd_hv_system_voltage_ro_fromS(imd_msg.imd_hv_system_voltage_ro) : 0.0F;
    voltage.hv_negative_to_earth =
        voltage.is_hv_negative_to_earth_voltage_reading_valid ? HT_CAN_imd_hv_neg_to_earth_voltage_ro_fromS(imd_msg.imd_hv_neg_to_earth_voltage_ro) : 0.0F;
    voltage.hv_positive_to_earth =
        voltage.is_hv_positive_to_earth_voltage_reading_valid ? HT_CAN_imd_hv_pos_to_earth_voltage_ro_fromS(imd_msg.imd_hv_pos_to_earth_voltage_ro) : 0.0F;
    voltage.measurement_counter = imd_msg.imd_voltage_meas_counter;
    voltage.last_recv_ms = curr_millis;
    voltage.received = true;

    _completeInfoRequest(msg.id);
}

void IMDInterface::receiveInfoITSystemCANMsg(const CAN_message_t& msg, uint32_t curr_millis)
{
    IMD_INFO_IT_SYSTEM_t imd_msg;
    Unpack_IMD_INFO_IT_SYSTEM_ht_can(&imd_msg, &msg.buf[0], msg.len);

    IMDInfoITSystem_s& it_system = _data.it_system;
    it_system.is_capacity_reading_valid = (imd_msg.imd_capacity_ro != imd_interface_defaults::SIGNAL_NOT_VALID_WORD);
    it_system.capacity_uf = it_system.is_capacity_reading_valid ? HT_CAN_imd_capacity_ro_fromS(imd_msg.imd_capacity_ro) : 0.0F;
    it_system.capacity_measurement_counter = imd_msg.imd_capacity_meas_counter;
    it_system.unbalance_percent = imd_msg.imd_unbalance;
    it_system.unbalance_measurement_counter = imd_msg.imd_unbalance_meas_counter;
    it_system.last_recv_ms = curr_millis;
    it_system.received = true;

    _completeInfoRequest(msg.id);
}

void IMDInterface::receiveRequestResponseCANMsg(const CAN_message_t& msg, uint32_t curr_millis)
{
    IMD_RESPONSE_t imd_msg;
    Unpack_IMD_RESPONSE_ht_can(&imd_msg, &msg.buf[0], msg.len);

    // Response (1.4.2.1): [index, Data1...Data7]
    // Error (1.4.2.2):    [0xFF, error code, requested index, 0xFF...]
    IMDRequestResponse_s& response = _data.last_response;
    if (imd_msg.imd_response_index == imd_interface_defaults::SIGNAL_NOT_VALID_BYTE)
    {
        response.index = imd_msg.imd_response_data2;
        response.error = static_cast<IMDRequestError_e>(imd_msg.imd_response_data1);
        response.data.fill(imd_interface_defaults::SIGNAL_NOT_VALID_BYTE);
    }
    else
    {
        response.index = imd_msg.imd_response_index;
        response.error = IMDRequestError_e::NONE;
        response.data = {imd_msg.imd_response_data1,
                         imd_msg.imd_response_data2,
                         imd_msg.imd_response_data3,
                         imd_msg.imd_response_data4,
                         imd_msg.imd_response_data5,
                         imd_msg.imd_response_data6,
                         imd_msg.imd_response_data7};
    }
    response.last_recv_ms = curr_millis;
    response.received = true;

    // Only a response (or error) for the index we asked about completes the pending request
    if (_request_pending && _pending_info_canid == 0 && response.index == _pending_index)
    {
        _request_pending = false;
    }
}

void IMDInterface::_completeInfoRequest(uint32_t msg_canid)
{
    if (_request_pending && _pending_info_canid != 0 && msg_canid == _pending_info_canid)
    {
        _request_pending = false;
        _pending_info_canid = 0;
    }
}

IMDData_s IMDInterface::getLatestData(uint32_t curr_millis)
{
    _data.is_imd_connected = isIMDConnected(curr_millis);
    return _data;
}

bool IMDInterface::isIMDConnected(uint32_t curr_millis) const
{
    return _data.general.received && ((curr_millis - _data.general.last_recv_ms) < _params.cyclic_msg_timeout_ms);
}

bool IMDInterface::hasInsulationFault() const
{
    const IMDAlarms_s& alarms = _data.general.alarms;
    return alarms.isolation_alarm || alarms.device_error || alarms.hv_positive_connection_failure || alarms.hv_negative_connection_failure
           || alarms.earth_connection_failure;
}

/* ---------- Requests ---------- */

bool IMDInterface::isRequestPending(uint32_t curr_millis)
{
    if (_request_pending && (curr_millis - _last_request_ms) >= _params.request_response_timeout_ms)
    {
        // no response: give up so the next request can go out
        _request_pending = false;
        _pending_info_canid = 0;
    }
    return _request_pending;
}

bool IMDInterface::_canSendRequest(uint32_t curr_millis)
{
    if (isRequestPending(curr_millis))
    {
        return false;
    }
    return !_has_sent_request || ((curr_millis - _last_request_ms) >= _params.min_request_period_ms);
}

void IMDInterface::_trackRequest(uint8_t index, uint32_t info_canid, uint32_t curr_millis)
{
    _request_pending = true;
    _pending_index = index;
    _pending_info_canid = info_canid;
    _last_request_ms = curr_millis;
    _has_sent_request = true;
}

bool IMDInterface::_sendPGNRequest(uint8_t index, uint8_t data1, uint8_t data2, uint8_t len, uint32_t curr_millis)
{
    if (!_canSendRequest(curr_millis))
    {
        return false;
    }

    IMD_REQUEST_t request = {};
    request.imd_request_index = index;
    request.imd_request_data1 = data1;
    request.imd_request_data2 = data2;

    // Same as CAN_util::enqueue_msg, but IMD_REQUEST is defined with DLC 3 and GET / control / some SET
    // commands must be sent shorter (1 or 2 bytes), so the length is overridden before enqueueing
    CAN_message_t msg = {};
    msg.id = Pack_IMD_REQUEST_ht_can(&request, msg.buf, &msg.len, (uint8_t*)&msg.flags.extended);
    msg.len = len;
    uint8_t buf[sizeof(CAN_message_t)] = {};
    memmove(buf, &msg, sizeof(CAN_message_t));
    ACUCANInterfaceInstance::instance().dv_can_tx_buffer.push_back(buf, sizeof(CAN_message_t));

    _trackRequest(index, 0, curr_millis);
    return true;
}

bool IMDInterface::requestPGNInfo(IMDInfoPGN_e info_pgn, uint32_t curr_millis)
{
    if (info_pgn >= IMDInfoPGN_e::NUM_PGNS || !_canSendRequest(curr_millis))
    {
        return false;
    }

    // Read PGN Info (1.4.1): data = requested PGN (LE, 3 bytes), e.g. INFO_GENERAL -> [0x01, 0xFF, 0x00]
    IMD_READ_PGN_INFO_t request = {};
    request.imd_requested_pgn = PGN_INFO_BASE | static_cast<uint8_t>(info_pgn);

    CAN_util::enqueue_msg(&request, &Pack_IMD_READ_PGN_INFO_ht_can, ACUCANInterfaceInstance::instance().dv_can_tx_buffer);

    // Completes when the requested message arrives. DeviceInfo has no single reply frame, so that
    // request just times out after request_response_timeout_ms.
    _trackRequest(0, infoCANId(info_pgn), curr_millis);
    return true;
}

/* Control commands (2.1): [index, Data1], data length 2 */

bool IMDInterface::resetIsoAlarm(uint32_t curr_millis)
{
    return _sendPGNRequest(imd_control_index::RESET_ISO_ALARM, 1, 0, 2, curr_millis);
}

bool IMDInterface::triggerSelfTest(IMDSelfTest_e self_test, uint32_t curr_millis)
{
    // The IMD only accepts a self test in R_iso_status = 0xFE
    if (_data.general.isolation_status != IMDIsolationStatus_e::NORMAL_OPERATION)
    {
        return false;
    }
    return _sendPGNRequest(imd_control_index::TRIGGER_SELF_TEST, static_cast<uint8_t>(self_test), 0, 2, curr_millis);
}

bool IMDInterface::factoryReset(uint32_t curr_millis)
{
    return _sendPGNRequest(imd_control_index::FACTORY_RESET, 1, 0, 2, curr_millis);
}

/* SET commands (2.2) */

bool IMDInterface::setSelfHoldingAlarm(bool enable, uint32_t curr_millis)
{
    // 0xFC = automatic iso-alarm reset, 0xFD = self-holding (must be reset via command)
    return setParameter(imd_set_index::SELF_HOLDING_ALARM, enable ? 0xFD : 0xFC, curr_millis);
}

bool IMDInterface::setActiveProfile(IMDProfile_e profile, uint32_t curr_millis)
{
    return setParameter(imd_set_index::ACTIVE_PROFILE, static_cast<uint8_t>(profile), curr_millis);
}

bool IMDInterface::setPowerOnProfile(IMDProfile_e profile, uint32_t curr_millis)
{
    return setParameter(imd_set_index::POWER_ON_PROFILE, static_cast<uint8_t>(profile), curr_millis);
}

bool IMDInterface::setIsolationErrorThreshold(uint16_t threshold_kohm, uint32_t curr_millis)
{
    return setParameter(imd_set_index::THRESHOLD_ERROR, threshold_kohm, curr_millis);
}

bool IMDInterface::setIsolationWarningThreshold(uint16_t threshold_kohm, uint32_t curr_millis)
{
    return setParameter(imd_set_index::THRESHOLD_WARNING, threshold_kohm, curr_millis);
}

bool IMDInterface::setPeriodicCycleTime(IMDInfoPGN_e info_pgn, uint8_t cycle_time_100ms, uint32_t curr_millis)
{
    // DeviceInfo is only sent at power on, it has no cycle time
    if (info_pgn == IMDInfoPGN_e::DEVICE_INFO || info_pgn >= IMDInfoPGN_e::NUM_PGNS)
    {
        return false;
    }

    // Data1 = PGN selector, Data2 = cycle time [100 ms]
    // The SET 0x79 selector is 0-based (0x00 = General ... 0x03 = IT-System, spec 2.2), one less than IMDInfoPGN_e
    const uint8_t selector = static_cast<uint8_t>(info_pgn) - 1;
    const uint16_t value = static_cast<uint16_t>(selector | (cycle_time_100ms << 8));
    return setParameter(imd_set_index::INTERFACE_CYCLE_TIME, value, curr_millis);
}

bool IMDInterface::setStatusLock(bool write_disable, uint32_t curr_millis)
{
    // 0xFC = parameter write enable, 0xFD = parameter write disable
    return setParameter(imd_set_index::STATUS_LOCK, write_disable ? 0xFD : 0xFC, curr_millis);
}

bool IMDInterface::setParameter(uint8_t index, uint16_t value, uint32_t curr_millis)
{
    // [index, AA, BB], parameter = 0xBBAA
    return _sendPGNRequest(
        index, static_cast<uint8_t>(value & 0xFF), static_cast<uint8_t>((value >> 8) & 0xFF), _setCommandLength(index), curr_millis);
}

/* GET commands (2.3) */

bool IMDInterface::getParameter(uint8_t index, uint32_t curr_millis, uint8_t data1)
{
    // Interface: PGN / cycle time also need the PGN selector in Data1
    const bool needs_data1 = (index == GET_INTERFACE_PGN || index == GET_INTERFACE_CYCLE_TIME);
    return _sendPGNRequest(index, data1, 0, needs_data1 ? 2 : 1, curr_millis);
}

/* ---------- Helpers ---------- */

uint8_t IMDInterface::_setCommandLength(uint8_t index)
{
    // Data length = 2 for single-byte parameters, 3 for word parameters (2.2 table)
    switch (index)
    {
        case imd_set_index::UNBALANCE_THRESHOLD:
        case imd_set_index::SELF_HOLDING_ALARM:
        case imd_set_index::ACTIVE_PROFILE:
        case imd_set_index::POWER_ON_PROFILE:
        case imd_set_index::VOLTAGE_MODE:
        case imd_set_index::STATUS_LOCK:
        case imd_set_index::INTERFACE_BAUDRATE:
        case imd_set_index::INTERFACE_SOURCE_ADDRESS:
        {
            return 2;
        }
        default:
        {
            return 3;
        }
    }
}
