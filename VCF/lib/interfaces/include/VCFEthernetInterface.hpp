#ifndef VCF_ETHERNET_INTERFACE_HPP
#define VCF_ETHERNET_INTERFACE_HPP

/* ETL Library */
#include <etl/singleton.h>

/* External Includes */
#include "EthernetAddressDefs.hpp"
#include "ProtobufMsgInterface.hpp"
#include "SharedFirmwareTypes.h"
#include "device_fw_version.h"
#include "ht_can_version.h"
#include "hytech_msgs.pb.h"
#include <QNEthernet.h>

/* Local Interface Includes */
#include "ADCInterface.hpp"
#include "DashboardInterface.hpp"
#include "PedalsSystem.hpp"
#include "SteeringSystem.hpp"
#include "VCFIRTempInterface.hpp"

using namespace qindesign::network;


class VCFEthernetInterface
{
  public:
    VCFEthernetInterface() = default;

    /**
     * @brief Starts Ethernet on the VCF IP and opens the VCF data send socket and the VCR data receive socket.
     */
    void init();

    /**
     * @brief Builds the hytech_msgs_VCFData_s protobuf message from the VCF interfaces and systems. Only builds it, does not send.
     */
    hytech_msgs_VCFData_s makeVCFDataETHMsg(ADCInterface& adc_int, DashboardInterface& dash_int, PedalsSystem& pedals_sys,
                                         SteeringSystem& steering_sys, VCFIRTempInterface& ir_temp_int);

    /**
     * @brief Sends a hytech_msgs_VCFData_s message on the VCF data port to VCR and to drivebrain.
     */
    void sendVCFDataETHMsg(const hytech_msgs_VCFData_s& msg);

    /**
     * @brief Reads one hytech_msgs_VCRData_s packet from the VCR data socket, if one arrived, and stores it with its receive time.
     * @param curr_millis current time in milliseconds
     */
    void receiveVCRDataETHMsg(unsigned long curr_millis);

    /**
     * @brief True if a VCR data packet was received within VCR_LINK_TIMEOUT_MS.
     */
    bool isVCRLinked(unsigned long curr_millis) const;

    /**
     * @brief Last VCR data message received. Only valid if isVCRLinked().
     */
    const hytech_msgs_VCRData_s& getLatestVCRData() const { return _latest_vcr_data; }

  private:
    static constexpr float SHDN_HIGH_THRESHOLD = 12.0f;           // threshold for shutdown being considered high
    static constexpr unsigned long VCR_LINK_TIMEOUT_MS = 500;     // 5 VCR send periods (VCR sends at 10 Hz)

    /* Ethernet Sockets */
    EthernetUDP _vcf_data_send_socket;
    EthernetUDP _vcr_data_recv_socket;

    hytech_msgs_VCRData_s _latest_vcr_data = {};
    unsigned long _last_vcr_data_recv_millis = 0;
    bool _has_received_vcr_data = false;
};

using VCFEthernetInterfaceInstance = etl::singleton<VCFEthernetInterface>;

#endif /* VCF_ETHERNET_INTERFACE_HPP */
