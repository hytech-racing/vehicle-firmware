#ifndef VCR_ETHERNET_INTERFACE_HPP
#define VCR_ETHERNET_INTERFACE_HPP

#include "controls.hpp"

/* External Includes */
#include "EthernetAddressDefs.hpp"
#include "ProtobufMsgInterface.hpp"
#include "SharedFirmwareTypes.h"
#include "device_fw_version.h"
#include "ht_can_version.h"
#include "hytech_msgs.pb.h"

#include <QNEthernet.h>
#include <algorithm>

/* Local Interface Includes */
#include "ADCInterface.hpp"
#include "InverterInterface.hpp"
#include "VCFInterface.hpp"

/* Local System Includes */
#include "DrivetrainSystem.hpp"
#include "VehicleStateMachine.hpp"

using namespace qindesign::network;


class VCREthernetInterface
{
  public:
    VCREthernetInterface() = default;

    /**
     * @brief Starts Ethernet on the VCR IP and opens the VCR data send socket and the VCF data receive socket.
     */
    void init();

    /**
     * @brief Builds the hytech_msgs_VCRData_s protobuf message from the VCR interfaces and systems. Only converts, does not send.
     */
    hytech_msgs_VCRData_s makeVCRDataETHMsg(
        const ADCInterface& adc_interface,
        const DrivetrainDynamicReport_s& drivetrain_data,
        const VCFInterface& vcf_interface,
        const VehicleStateMachine& vehicle_state_machine,
        const DrivetrainSystem& drivetrain_system,
        const InverterInterface& fl_inverter,
        const InverterInterface& fr_inverter,
        const InverterInterface& rl_inverter,
        const InverterInterface& rr_inverter,
        const VCRControls& vcr_controls);

    /**
     * @brief Sends a hytech_msgs_VCRData_s message on the VCR data port to drivebrain and to VCF.
     */
    void sendVCRDataETHMsg(const hytech_msgs_VCRData_s& msg);

    /**
     * @brief Reads one hytech_msgs_VCFData_s packet from the VCF data socket, if one arrived, and stores it with its receive time.
     * @param curr_millis current time in milliseconds
     */
    void receiveVCFDataETHMsg(unsigned long curr_millis);

    /**
     * @brief True if a VCF data packet was received within VCF_LINK_TIMEOUT_MS.
     */
    bool isVCFLinked(unsigned long curr_millis) const;

    /**
     * @brief Last VCF data message received. Only valid if isVCFLinked().
     */
    const hytech_msgs_VCFData_s& getLatestVCFData() const { return _latest_vcf_data; }

  private:
    static constexpr unsigned long VCF_LINK_TIMEOUT_MS = 500; // 5 VCF send periods (VCF sends at 10 Hz)

    /**
     * @brief Copies an InverterFeedbackData_s into the protoc struct hytech_msgs_InverterData_s.
     */
    void _copyInverterData(const InverterFeedbackData_s& original, hytech_msgs_InverterData_s& destination);

    /**
     * @brief Copies the FL / FR / RL / RR members of one veh_vec-like struct into another.
     */
    template <typename from_T, typename to_T>
    void _copyVehVecMembers(const from_T& from, to_T& to)
    {
        to.FL = from.FL;
        to.FR = from.FR;
        to.RL = from.RL;
        to.RR = from.RR;
    };

    /* Ethernet Sockets */
    EthernetUDP _vcr_data_send_socket;
    EthernetUDP _vcf_data_recv_socket;

    hytech_msgs_VCFData_s _latest_vcf_data = {};
    unsigned long _last_vcf_data_recv_millis = 0;
    bool _has_received_vcf_data = false;
};

using VCREthernetInterfaceInstance = etl::singleton<VCREthernetInterface>;

#endif /* VCR_ETHERNET_INTERFACE_HPP */
