#ifndef IMD_INTERFACE_HPP
#define IMD_INTERFACE_HPP

/**
 * Bender (IMD) ISOMETER iso175C-32-SS CAN interface
 *
 * CAN-ID (29-bit, extended):
 *   bits 28-26  priority (6 = cyclic/requests, 7 = transport protocol)
 *   bit  25     reserved (0)
 *   bit  24     data page (0)
 *   bits 23-16  PF: PDU Format
 *   bits 15-8   PS: PDU Specific (destination address or group extension, see PDU1 / PDU2 below)
 *   bits 7-0    SA: source address (iso175 default 0xF4, ACU 0x17)
 *
 * PGN: Parameter Group Number. Identifies a message, 18-bit part of the 29-bit ID (bits 25-8).
 * SPN: Suspect Parameter Number. Identifies a signal inside a message.
 * PDU: Protocol Data Unit, J1939's name for the message format. PF decides which of the two it is:
 *   - PDU1 (PF < 0xF0): sent to one device. PS = destination address.
 *   - PDU2 (PF >= 0xF0): broadcast, no destination. PS is part of the PGN (group extension).
 *
 * Byte order is little endian:
 *   DataWord  = [LowByte, HighByte]
 *   DataDWord = [LowWord, HighWord]
 */

/**
 * How the IMD uses PGNs (J1939 spec D00415 N):
 *
 *  What you want                        | PGN used                      | Why
 *  -------------------------------------|-------------------------------|---------------------------------------------
 *  The IMD's measurements               | 0xFF01...0xFF04 (PGN_Info_xx) | Bender's own broadcast PGNs (PDU2), sent
 *                                       |                               | on their own. Only General is on by default.
 *  One info message on demand           | 0xEA00 (J1939 Request)        | Standard "please send PGN X" message every
 *                                       |                               | J1939 device understands. The IMD answers by
 *                                       |                               | sending that info message on its normal ID.
 *  Control, SET and GET commands        | 0xEF00 (Proprietary A)        | J1939 has no standard messages for these, so
 *                                       |                               | Bender defines them inside Proprietary A.
 *  The reply to a command               | 0xEF00 (Proprietary A)        | Same channel in the other direction, addressed
 *                                       |                               | back to the requester.
 *
 * 0xEF00 "Proprietary A" is a PGN J1939 reserves for manufacturer-defined, point-to-point (PDU1) messages.
 * Bender has one such PGN but many commands, so every command shares it: Data 0 (the index) says which
 * command it is and Data 1...7 carry its value. The reply echoes the index in Data 0. Being PDU1, its low
 * byte is the destination, which is why the datasheet writes it as 0xEFgg (sent to the IMD at 0xF4,
 * replies sent to the ACU at 0x17).
 */

/**
 * Messages handled by this interface:
 *
 * Received (IMD -> ACU):
 * Cyclic info: the IMD broadcasts these on its own.
 *  - IMD_INFO_GENERAL           (0x18FF01F4)  PGN_Info_General (0xFF01 / 65281)            sent by default every 100 ms
 *  - IMD_INFO_ISOLATION_DETAIL  (0x18FF02F4)  PGN_Info_IsolationDetail (0xFF02 / 65282)    deactivated by default
 *  - IMD_INFO_VOLTAGE           (0x18FF03F4)  PGN_Info_Voltage (0xFF03 / 65283)            deactivated by default
 *  - IMD_INFO_IT_SYSTEM         (0x18FF04F4)  PGN_Info_IT-System (0xFF04 / 65284)          deactivated by default
 *      deactivated messages can be read once with requestPGNInfo() or enabled with setPeriodicCycleTime()
 *  - IMD_RESPONSE               (0x18EF17F4)  PGN_Response / Error, PGN 0xEF00 (to ACU 0x17)
 *      reply / error for every control, SET and GET command
 *
 * Sent (ACU -> IMD):
 *  - IMD_READ_PGN_INFO          (0x18EAFF17)  Read PGN_Info_xx, PGN 0xEA00 (J1939 Request, to all)  [1.4.1]
 *      ask the IMD to send one PGN_Info message once
 *  - IMD_REQUEST                (0x18EFF417)  PGN_Request 0xEFgg, PGN 0xEF00 (to IMD 0xF4)
 *      all control, SET and GET commands (byte 0 = command index)
 *
 * @note 0xEA00 (Read PGN Info) is the standard J1939 request message: any device can send it, and its
 *       data says which PGN it wants. The IMD answers by sending that message on its normal ID, exactly as
 *       if it were sending it periodically, which is why requestPGNInfo() completes when that ID arrives.
 *       0xEF00 (PGN_Request) is the iso175's own command message: Data 0 says which command, and the reply
 *       on IMD_RESPONSE echoes it, which is how receiveRequestResponseCANMsg() matches it to the pending request.
 * @warning DeviceInfo holds the device type, serial number and part number. It is 42 bytes, so the IMD sends it
 *          with the J1939 transport protocol: 1 TP.CM_BAM frame + 6 TP.DT frames at power-up or when requested.
 *          Reassembling it takes too much extra code, so it is omitted.
 */


/* ETL Library */
#include <etl/singleton.h>

/* External Includes */
#include "FlexCAN_T4.h"
#include "SharedFirmwareTypes.h"
#include "ht_can.h"

#include <array>


namespace imd_interface_defaults
{
    constexpr uint32_t CYCLIC_MSG_TIMEOUT_MS = 500;         // PGN_Info_General is sent every 100 ms by default
    constexpr uint32_t REQUEST_RESPONSE_TIMEOUT_MS = 200;   // typical reaction time < 100 ms
    constexpr uint32_t MIN_REQUEST_PERIOD_MS = 100;         // max request rate 10 Hz

    // Signal not valid values
    constexpr uint8_t SIGNAL_NOT_VALID_BYTE = 0xFF;
    constexpr uint16_t SIGNAL_NOT_VALID_WORD = 0xFFFF;
}; // namespace imd_interface_defaults


/* ============================== Command indices (Data 0 of IMD_REQUEST) ============================== */

/**
 * Control command indices (2.1), sent with PGN_Request, data length 2
 */
namespace imd_control_index
{
    constexpr uint8_t RESET_ISO_ALARM = 0x33;
    constexpr uint8_t TRIGGER_SELF_TEST = 0x57;
    constexpr uint8_t FACTORY_RESET = 0x6F;
}; // namespace imd_control_index

/**
 * SET command indices (2.2), sent with PGN_Request, value = 0xBBAA (Data1 = AA, Data2 = BB).
 * Only the indices used by the SET functions or the data length table; other indices can be sent
 * with setParameter() using the value from the spec.
 */
namespace imd_set_index
{
    constexpr uint8_t UNBALANCE_THRESHOLD = 0x2F;
    constexpr uint8_t SELF_HOLDING_ALARM = 0x31;
    constexpr uint8_t ACTIVE_PROFILE = 0x39;
    constexpr uint8_t POWER_ON_PROFILE = 0x3B;
    constexpr uint8_t THRESHOLD_ERROR = 0x47;
    constexpr uint8_t THRESHOLD_WARNING = 0x4B;
    constexpr uint8_t VOLTAGE_MODE = 0x65;
    constexpr uint8_t STATUS_LOCK = 0x6B;
    constexpr uint8_t INTERFACE_CYCLE_TIME = 0x79;     // firmware >= D720V1.01
    constexpr uint8_t INTERFACE_BAUDRATE = 0x7B;       // firmware >= D720V1.01
    constexpr uint8_t INTERFACE_SOURCE_ADDRESS = 0x7D; // firmware >= D720V1.01
}; // namespace imd_set_index


/* ============================== Enums ============================== */

/**
 * Messages IMD can be asked to send once with a Read PGN_Info_xx request (pg 4).
 * The request (IMD_READ_PGN_INFO) is 3 bytes: Data0 = this value, Data1 = 0xFF, Data2 = 0x00.
 */
enum class IMDInfoPGN_e : uint8_t
{
    DEVICE_INFO = 0x00,
    INFO_GENERAL = 0x01,
    INFO_ISOLATION_DETAIL = 0x02,
    INFO_VOLTAGE = 0x03,
    INFO_IT_SYSTEM = 0x04,
    NUM_PGNS
};

/**
 * A measurement profile sets how the IMD/iso175 measures insulation resistance between HV and chassis.
 *
 * Fast startup (profiles 1 and 3) is used since a full measurement can take tens of seconds,
 * so for the first few seconds after power-up the IMD reports an estimate every 200 ms. OKHS is valid within <= 5 s.
 *
 * The IMD keeps two profile settings:
 *  - Power-On profile: Saved in the IMD's memory and survives power cycles. Copied into active profile on boot.
 *  - Active profile: Profile in use right now. Not saved, so it resets on restart.
 */
enum class IMDProfile_e : uint8_t
{
    STANDARD_FAST_STARTUP = 1, // default
    STANDARD = 2,
    HIGH_CAPACITY_FAST_STARTUP = 3,
    HIGH_CAPACITY = 4,
    DISTURBED = 5,
    SERVICE = 6,
};

/**
 * Enum defines R_iso_status in the datasheet (pg 9).
 */
enum class IMDIsolationStatus_e : uint8_t
{
    ESTIMATED_DURING_STARTUP = 0xFC,      // estimated isolation value during startup
    FIRST_MEASURED_DURING_STARTUP = 0xFD, // first not estimated measurement has finished, but statistical averaging (up to 12) has not.
    NORMAL_OPERATION = 0xFE,
    SIGNAL_NOT_VALID = 0xFF,
};

/**
 * Status: Device_Activity
 */
enum class IMDDeviceActivity_e : uint8_t
{
    INITIALIZATION = 0,
    NORMAL_OPERATION = 1,
    SELF_TEST = 2,
    SIGNAL_NOT_VALID = 0xFF,
};

/**
 * Self test: Trigger_self_test (Data1)
 */
enum class IMDSelfTest_e : uint8_t
{
    OFFLINE = 1,                   // takes <= 1 s
    OFFLINE_AND_COMMUNICATION = 2, // also pulls OKHS low for ~5 s
};

/**
 * PGN_Request error codes (pg 5)
 */
enum class IMDRequestError_e : uint8_t
{
    NONE = 0x00,
    UNKNOWN_OR_INVALID_REQUEST = 0x23,
    SET_FAILED_PARAMETER_LOCKED = 0x24,
    DATA1_RANGE_OVERFLOW = 0x25,
    DATA2_RANGE_OVERFLOW = 0x26,
    PGN_ALREADY_IN_USE = 0x27,
    WRITE_FAILED = 0x28,
    READ_FAILED = 0x29,
};


/* ============================== Data structs ============================== */

/**
 * @struct Status: Warnings_and_Alarms bits (0x6C)(pg 11)
 */
struct IMDAlarms_s
{
    bool device_error = false;
    bool hv_positive_connection_failure = false;
    bool hv_negative_connection_failure = false;
    bool earth_connection_failure = false;
    bool isolation_alarm = false;     // isolation value below threshold error
    bool isolation_warning = false;   // isolation value below threshold warning
    bool isolation_outdated = false;  // time since last measurement >= measurement timeout
    bool unbalance_alarm = false;     // unbalance value below threshold
    bool undervoltage_alarm = false;
    bool unsafe_to_start = false;
    bool earthlift_open = false;
};

/// NOTE: Below are structs laying out the 4 main messages: PGN_Info_General, PGN_Info_IsolationDetail, PGN_Info_Voltage, PGN_Info_IT-System

/**
 * @struct IMD_INFO_GENERAL = PGN_Info_General (sent every 100 ms by default)
 */
struct IMDInfoGeneral_s
{
    uint16_t isolation_resistance_corrected_kohm = imd_interface_defaults::SIGNAL_NOT_VALID_WORD; // measurement error has been accounted for, 65535 = SNV
    IMDIsolationStatus_e isolation_status = IMDIsolationStatus_e::SIGNAL_NOT_VALID;
    uint8_t measurement_counter = 0;
    IMDAlarms_s alarms;
    IMDDeviceActivity_e device_activity = IMDDeviceActivity_e::SIGNAL_NOT_VALID;
    uint32_t last_recv_ms = 0;
    bool received = false;
};

/**
 * @struct IMD_INFO_ISOLATION_DETAIL = PGN_Info_IsolationDetail (deactivated by default)
 */
struct IMDInfoIsolationDetail_s
{
    uint16_t isolation_resistance_negative_kohm = imd_interface_defaults::SIGNAL_NOT_VALID_WORD;    // [0, 50'000] 65'535 = SNV
    uint16_t isolation_resistance_positive_kohm = imd_interface_defaults::SIGNAL_NOT_VALID_WORD;    // [0, 50'000] 65'535 = SNV
    uint16_t isolation_resistance_original_kohm = imd_interface_defaults::SIGNAL_NOT_VALID_WORD;    // [0, 50'000] 65'535 = SNV
    uint8_t measurement_counter = 0;                                                                // 0...255
    uint8_t quality_percent = imd_interface_defaults::SIGNAL_NOT_VALID_BYTE;                        // 0...100 %, 255 = SNV
    uint32_t last_recv_ms = 0;
    bool received = false;
};

/**
 * @struct IMD_INFO_VOLTAGE = PGN_Info_Voltage (deactivated by default)
 */
struct IMDInfoVoltage_s
{
    volt hv_system = 0.0F;                  // [-1606.4, +1606.35 V]
    volt hv_negative_to_earth = 0.0F;       // [-1606.4, +1606.35 V]
    volt hv_positive_to_earth = 0.0F;       // [-1606.4, +1606.35 V]
    bool is_hv_system_voltage_reading_valid = false;
    bool is_hv_negative_to_earth_voltage_reading_valid = false;
    bool is_hv_positive_to_earth_voltage_reading_valid = false;
    uint8_t measurement_counter = 0;
    uint32_t last_recv_ms = 0;
    bool received = false;
};

/**
 * @struct IMD_INFO_IT_SYSTEM = PGN_Info_IT-System (deactivated by default)
 */
struct IMDInfoITSystem_s
{
    float capacity_uf = 0.0F;   // [0.1, 20.0] uF (raw 1...200 x 0.1 uF), only valid if is_capacity_reading_valid
    bool is_capacity_reading_valid = false;
    uint8_t capacity_measurement_counter = 0;
    uint8_t unbalance_percent = imd_interface_defaults::SIGNAL_NOT_VALID_BYTE; // 0…100, 0 % = HV+, 50 % = HV/2, 100 % = HV-, 255 = SNV
    uint8_t unbalance_measurement_counter = 0;
    uint32_t last_recv_ms = 0;
    bool received = false;
};

/**
 * Last response to a GET / SET / control PGN_Request
 */
struct IMDRequestResponse_s
{
    uint8_t index = 0;                  // index the response belongs to
    std::array<uint8_t, 7> data = {};   // Data1...Data7 (unused bytes are 0xFF)
    IMDRequestError_e error = IMDRequestError_e::NONE;
    uint32_t last_recv_ms = 0;
    bool received = false;

    /**
     * @return Data1/Data2 as a little-endian word (most GET values)
     */
    uint16_t getWord() const { return static_cast<uint16_t>(data[0] | (data[1] << 8)); }
};

/**
 * Everything the interface knows about the IMD
 */
struct IMDData_s
{
    IMDInfoGeneral_s general;
    IMDInfoIsolationDetail_s isolation_detail;
    IMDInfoVoltage_s voltage;
    IMDInfoITSystem_s it_system;
    IMDRequestResponse_s last_response;
    bool is_imd_connected = false; // PGN_Info_General received within CYCLIC_MSG_TIMEOUT_MS
};

struct IMDInterfaceParams_s
{
    uint32_t cyclic_msg_timeout_ms;
    uint32_t request_response_timeout_ms;
    uint32_t min_request_period_ms;
};


/* ============================== Interface ============================== */

class IMDInterface
{
  public:
    IMDInterface(
        IMDInterfaceParams_s params =
            {.cyclic_msg_timeout_ms = imd_interface_defaults::CYCLIC_MSG_TIMEOUT_MS,
             .request_response_timeout_ms = imd_interface_defaults::REQUEST_RESPONSE_TIMEOUT_MS,
             .min_request_period_ms = imd_interface_defaults::MIN_REQUEST_PERIOD_MS})
        : _params(params) {};

    /* ---------- Receive ---------- */

    void receiveInfoGeneralCANMsg(const CAN_message_t& msg, uint32_t curr_millis);
    void receiveInfoIsolationDetailCANMsg(const CAN_message_t& msg, uint32_t curr_millis);
    void receiveInfoVoltageCANMsg(const CAN_message_t& msg, uint32_t curr_millis);
    void receiveInfoITSystemCANMsg(const CAN_message_t& msg, uint32_t curr_millis);
    void receiveRequestResponseCANMsg(const CAN_message_t& msg, uint32_t curr_millis);

    /**
     * @return latest decoded data, with is_imd_connected updated against curr_millis
     */
    IMDData_s getLatestData(uint32_t curr_millis);

    /**
     * @return true if PGN_Info_General was received within the cyclic timeout
     */
    bool isIMDConnected(uint32_t curr_millis) const;

    /**
     * @return true if the IMD reports an insulation fault: iso alarm, device error or a connection failure
     */
    bool hasInsulationFault() const;

    /* ---------- Requests (all return false while another request is pending or rate limited) ---------- */

    /** @return true if a request is waiting for its response */
    bool isRequestPending(uint32_t curr_millis);

    /** Read PGN Info (1.4.1): ask the IMD to send one PGN_Info_* message, e.g. one that is deactivated */
    bool requestPGNInfo(IMDInfoPGN_e info_pgn, uint32_t curr_millis);

    /* Control commands (2.1) */
    bool resetIsoAlarm(uint32_t curr_millis);
    /** Only accepted by the IMD in R_iso_status = NORMAL_OPERATION, so this returns false otherwise */
    bool triggerSelfTest(IMDSelfTest_e self_test, uint32_t curr_millis);
    /** Requires Status: Lock = parameter write enable */
    bool factoryReset(uint32_t curr_millis);

    /* SET commands (2.2) */
    bool setSelfHoldingAlarm(bool enable, uint32_t curr_millis);
    bool setActiveProfile(IMDProfile_e profile, uint32_t curr_millis);
    bool setPowerOnProfile(IMDProfile_e profile, uint32_t curr_millis);
    /** @param threshold_kohm 30...2000 kOhm */
    bool setIsolationErrorThreshold(uint16_t threshold_kohm, uint32_t curr_millis);
    /** @param threshold_kohm 30...2000 kOhm */
    bool setIsolationWarningThreshold(uint16_t threshold_kohm, uint32_t curr_millis);
    /** @param cycle_time_100ms 0 = deactivated, 1...250 in 100 ms steps (firmware >= D720V1.01) */
    bool setPeriodicCycleTime(IMDInfoPGN_e info_pgn, uint8_t cycle_time_100ms, uint32_t curr_millis);
    /** @param write_disable true = parameter write disable, false = parameter write enable */
    bool setStatusLock(bool write_disable, uint32_t curr_millis);

    /**
     * Generic SET command: sends [index, value low byte, value high byte] with the data length the
     * spec lists for that index. The response lands in getLatestData().last_response.
     */
    bool setParameter(uint8_t index, uint16_t value, uint32_t curr_millis);

    /**
     * Generic GET command. The response lands in getLatestData().last_response.
     * @param data1 only sent for INTERFACE_PGN / INTERFACE_CYCLE_TIME (PGN selector)
     */
    bool getParameter(uint8_t index, uint32_t curr_millis, uint8_t data1 = 0);

  private:
    IMDInterfaceParams_s _params;
    IMDData_s _data;

    /* Request tracking (1.4: wait for the response, max 10 Hz) */
    bool _request_pending = false;
    uint8_t _pending_index = 0;
    uint32_t _pending_info_canid = 0; // set when the pending request is a Read PGN Info
    uint32_t _last_request_ms = 0;
    bool _has_sent_request = false;

    /** Clears the pending request if msg_canid is the PGN_Info a Read PGN Info was waiting on */
    void _completeInfoRequest(uint32_t msg_canid);

    /** @return true if a new request may be sent now */
    bool _canSendRequest(uint32_t curr_millis);

    /** Sends IMD_REQUEST with len data bytes (index, data1, data2) and marks the request pending */
    bool _sendPGNRequest(uint8_t index, uint8_t data1, uint8_t data2, uint8_t len, uint32_t curr_millis);

    /** Starts tracking a request that was just enqueued as the pending request */
    void _trackRequest(uint8_t index, uint32_t info_canid, uint32_t curr_millis);

    /** @return the data length the spec lists for a SET index (2 or 3) */
    static uint8_t _setCommandLength(uint8_t index);
};

using IMDInterfaceInstance = etl::singleton<IMDInterface>;

#endif // IMD_INTERFACE_HPP
