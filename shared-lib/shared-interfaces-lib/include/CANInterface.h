#ifndef CANINTERFACE
#define CANINTERFACE

#include "FlexCAN_T4.h"
#include "etl/delegate.h"

#include <cstdint>
#include <cstring>


/**
 * @brief CAN setup function for flexcan devices
 *
 * @tparam CAN_DEVICE the type of the CAN device being used (flexcan has all sorts of template args im not gonna call out here)
 * @param CAN_dev ref to the CAN device to be setup
 * @param baudrate the baudrate to set the device to have
 * @param on_recv_func the receive function callback that will get registered to be ran on the receive of a CAN message
 */
template <typename CAN_DEVICE>
void handle_CAN_setup(CAN_DEVICE& CAN_dev, uint32_t baudrate, void (*on_recv_func)(const CAN_message_t& msg))
{
    CAN_dev.begin();
    CAN_dev.setBaudRate(baudrate);
    CAN_dev.setMaxMB(16);
    CAN_dev.enableFIFO();
    CAN_dev.enableFIFOInterrupt();
    CAN_dev.onReceive(on_recv_func);
}

// reads from receive buffer updating the current message frame from a specific receive buffer
// TODO ensure that all of the repeated interfaces are at the correct IDs
/*
 Reads from the specified receive buffer and passes through messages to
 the callback associated with the CAN message ID.
*/

/**
 * @enum CanInterfaceType_e
 *
 * Provides the different can interfaces we use
 * so that they can be referenced in generic methods
 * such as process_ring_buffer
 */
enum CANInterfaceType_e
{
    ACU,
    CCU,
    CHARGER,
    EM,
    FAUX,
    RAUX,
    TELEM,
    INVERTER,
    DV
};

/**
 * @brief handles reading from a receive buffer updating the current message frame from a specific receive buffer. pass through messages to the callback
 * specified using the delegate function
 *
 * @tparam BufferType CAN message receive buffer type (::pop_front(buf, len))
 * @tparam InterfaceContainer the type of struct holding refs / pointers to CAN interfaces that have receive callbacks
 * @param rx_buffer ref to receive buffer being received from
 * @param interfaces ref to interfaces struct (passed to the recv_switch_function)
 * @param curr_millis current millis
 * @param recv_switch_func the receive function that gets called and is given the interfaces ref, CAN message struct and millis timestamp. expected to contain
 * switch statement.
 */
template <typename BufferType, typename InterfaceContainer>
void process_ring_buffer(
    BufferType& rx_buffer,
    InterfaceContainer& interfaces,
    unsigned long curr_millis,
    etl::delegate<void(InterfaceContainer& interfaces, const CAN_message_t& CAN_msg, unsigned long curr_millis, CANInterfaceType_e interface_type)>
        recv_switch_func,
    CANInterfaceType_e interface_type)
{
    while (rx_buffer.available())
    {
        CAN_message_t recvd_msg;
        uint8_t buf[sizeof(CAN_message_t)];
        rx_buffer.pop_front(buf, sizeof(CAN_message_t));
        memmove(&recvd_msg, buf, sizeof(recvd_msg));
        recv_switch_func(interfaces, recvd_msg, curr_millis, interface_type);
    }
}

/**
 * @brief CAN FD setup function for FlexCAN FD devices (Teensy 4.x CAN3 is the only FD-capable controller).
 *
 * Sets up 64-byte mailboxes so the controller can send and receive full CAN FD frames. Classic CAN frames (<= 8 bytes) are
 * still sent and received on an FD bus; they arrive as a CANFD_message_t with edl == 0.
 *
 * IMPORTANT: setBaudRate(CANFD_timings_t) sets the CAN clock for ALL FlexCAN controllers, so this MUST be called BEFORE
 * handle_CAN_setup() for the classic buses, or their bit timing will be wrong.
 *
 * @tparam CAN_DEVICE the type of FD CAN device being used (FlexCAN_T4FD<CAN3, ...>)
 * @param CAN_dev ref to the CAN device to be setup
 * @param timings the CAN FD timings (nominal + data bitrate) to set the device to have
 * @param on_recv_func the receive function callback that will get registered to be ran on the receive of a CAN message
 * @return false if no valid bit timing exists for the selected clock
 */
template <typename CAN_DEVICE>
bool handle_CANFD_setup(CAN_DEVICE& CAN_dev, const CANFD_timings_t& timings, void (*on_recv_func)(const CANFD_message_t& msg))
{
    constexpr uint8_t MAILBOX_PAYLOAD_BYTES = 64;
    constexpr uint8_t NUM_RX_MAILBOXES = 10;

    CAN_dev.begin();
    const bool set_baud = CAN_dev.setBaudRate(timings);
    const uint8_t num_mailboxes = CAN_dev.setRegions(MAILBOX_PAYLOAD_BYTES);
    for (uint8_t i = 0; i < num_mailboxes; i++)
    {
        CAN_dev.setMB(static_cast<FLEXCAN_MAILBOX>(i), i < NUM_RX_MAILBOXES ? RX : TX, STD);
    }
    CAN_dev.enableMBInterrupts();
    CAN_dev.onReceive(on_recv_func);
    return set_baud;
}

/**
 * @brief Same as process_ring_buffer(), but for an RX buffer that holds CANFD_message_t frames.
 */
template <typename BufferType, typename InterfaceContainer>
void process_ring_buffer_FD(
    BufferType& rx_buffer,
    InterfaceContainer& interfaces,
    unsigned long curr_millis,
    etl::delegate<void(InterfaceContainer& interfaces, const CANFD_message_t& CAN_msg, unsigned long curr_millis, CANInterfaceType_e interface_type)>
        recv_switch_func,
    CANInterfaceType_e interface_type)
{
    while (rx_buffer.available())
    {
        CANFD_message_t recvd_msg;
        uint8_t buf[sizeof(CANFD_message_t)];
        rx_buffer.pop_front(buf, sizeof(CANFD_message_t));
        memmove(&recvd_msg, buf, sizeof(recvd_msg));
        recv_switch_func(interfaces, recvd_msg, curr_millis, interface_type);
    }
}

namespace CAN_util
{
    /**
     * @brief Wraps a classic CAN frame in a CANFD_message_t so it can go in an FD TX buffer. EDL and BRS are cleared, so it
     *        is still sent as a classic CAN frame.
     */
    inline CANFD_message_t to_fd_msg(const CAN_message_t& msg)
    {
        CANFD_message_t fd_msg;
        fd_msg.id = msg.id;
        fd_msg.flags.extended = msg.flags.extended;
        fd_msg.edl = 0;
        fd_msg.brs = 0;
        fd_msg.len = msg.len;
        memcpy(fd_msg.buf, msg.buf, msg.len);
        return fd_msg;
    }

    template <typename can_struct, typename queue_type>
    void enqueue_msg(can_struct* structure, uint32_t (*pack_function)(can_struct*, uint8_t*, uint8_t*, uint8_t*), queue_type& CAN_msg_out_queue)
    {
        CAN_message_t can_msg;
        can_msg.id = pack_function(structure, can_msg.buf, &can_msg.len, (uint8_t*)&can_msg.flags.extended);
        uint8_t buf[sizeof(CAN_message_t)] = {};
        memmove(buf, &can_msg, sizeof(CAN_message_t));
        CAN_msg_out_queue.push_back(buf, sizeof(CAN_message_t));
    }

    template <typename can_struct, typename queue_type>
    void enqueue_msg(can_struct* structure, uint32_t (*pack_function)(can_struct*, uint8_t*, uint8_t*, uint8_t*), queue_type& CAN_msg_out_queue, uint32_t id)
    {
        CAN_message_t can_msg;
        pack_function(structure, can_msg.buf, &can_msg.len, (uint8_t*)&can_msg.flags.extended);
        can_msg.id = id;
        uint8_t buf[sizeof(CAN_message_t)] = {};
        memmove(buf, &can_msg, sizeof(CAN_message_t));
        CAN_msg_out_queue.push_back(buf, sizeof(CAN_message_t));
    }

    /**
     * @brief Same as enqueue_msg(), but for a TX buffer on a CAN FD bus (one whose entries are CANFD_message_t). The frame is
     *        still sent as a classic CAN frame. Picked automatically by overload resolution, so callers don't change.
     */
    template <typename can_struct, uint16_t BUFFER_LENGTH>
    void enqueue_msg(can_struct* structure, uint32_t (*pack_function)(can_struct*, uint8_t*, uint8_t*, uint8_t*),
                     Circular_Buffer<uint8_t, BUFFER_LENGTH, sizeof(CANFD_message_t)>& CAN_msg_out_queue)
    {
        CAN_message_t can_msg;
        can_msg.id = pack_function(structure, can_msg.buf, &can_msg.len, (uint8_t*)&can_msg.flags.extended);
        const CANFD_message_t fd_msg = to_fd_msg(can_msg);
        uint8_t buf[sizeof(CANFD_message_t)] = {};
        memmove(buf, &fd_msg, sizeof(CANFD_message_t));
        CAN_msg_out_queue.push_back(buf, sizeof(CANFD_message_t));
    }

    /**
     * @brief Same as enqueue_msg() with an explicit id, but for a TX buffer on a CAN FD bus. Sent as a classic CAN frame.
     */
    template <typename can_struct, uint16_t BUFFER_LENGTH>
    void enqueue_msg(can_struct* structure, uint32_t (*pack_function)(can_struct*, uint8_t*, uint8_t*, uint8_t*),
                     Circular_Buffer<uint8_t, BUFFER_LENGTH, sizeof(CANFD_message_t)>& CAN_msg_out_queue, uint32_t id)
    {
        CAN_message_t can_msg;
        pack_function(structure, can_msg.buf, &can_msg.len, (uint8_t*)&can_msg.flags.extended);
        can_msg.id = id;
        const CANFD_message_t fd_msg = to_fd_msg(can_msg);
        uint8_t buf[sizeof(CANFD_message_t)] = {};
        memmove(buf, &fd_msg, sizeof(CANFD_message_t));
        CAN_msg_out_queue.push_back(buf, sizeof(CANFD_message_t));
    }

    /**
     * @brief Packs a CAN FD message and pushes it onto an FD TX buffer. Sets EDL (FD frame) and BRS (data phase at the FD data bitrate).
     */
    template <typename can_struct, typename queue_type>
    void enqueue_fd_msg(can_struct* structure, uint32_t (*pack_function)(can_struct*, uint8_t*, uint8_t*, uint8_t*), queue_type& CAN_msg_out_queue)
    {
        CANFD_message_t can_msg;
        can_msg.id = pack_function(structure, can_msg.buf, &can_msg.len, (uint8_t*)&can_msg.flags.extended);
        can_msg.edl = 1;
        can_msg.brs = 1;
        uint8_t buf[sizeof(CANFD_message_t)] = {};
        memmove(buf, &can_msg, sizeof(CANFD_message_t));
        CAN_msg_out_queue.push_back(buf, sizeof(CANFD_message_t));
    }


    /**
     * @brief Converts a frame received on an FD bus back to a classic CAN_message_t, so the existing classic receive
     *        handlers can decode it.
     * @return false if the frame has more than 8 data bytes (a real CAN FD frame), in which case classic_msg is not written.
     */
    inline bool to_classic_msg(const CANFD_message_t& msg, CAN_message_t& classic_msg)
    {
        if (msg.len > sizeof(classic_msg.buf))
        {
            return false;
        }
        classic_msg.id = msg.id;
        classic_msg.flags.extended = msg.flags.extended;
        classic_msg.len = msg.len;
        memcpy(classic_msg.buf, msg.buf, msg.len);
        return true;
    }
} // namespace CAN_util

#endif /* CANINTERFACE */
