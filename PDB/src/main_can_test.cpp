/* External Includes */
#include <Arduino.h>
#include <stm32h7xx_hal.h>
#include <stm32h750xx.h>
#include <stm32h7xx_hal_fdcan.h>
#include <etl/singleton.h>

#include "SharedFirmwareTypes.h"
#include "STM32_CANInterface.hpp"

#include "Pins.h"

const uint32_t MSG_ID = 0x16;
const uint8_t MSG_DATA = 0x46;

const uint32_t DELAY = 10;

// contents from PDB_InterfaceTasks.cpp
const STM32CANConfig_s CAN_CONFIG = {
        .instance = FDCAN1,
        .rx_pin = PDBPins::FDCAN1_RX,
        .tx_pin = PDBPins::FDCAN1_TX,
        .kernel_clock_source = RCC_FDCANCLKSOURCE_PLL,
        .nominal_prescaler = 5,
        .nominal_sync_jump_width = 2,
        .nominal_time_seg1 = 13,
        .nominal_time_seg2 = 2,
        .auto_retransmission = false,
        .rx_fifo_elements = 8,
        .tx_fifo_elements = 8,
    };

void on_recv(const CAN_message_t &msg)
{
    Serial.print("recieved");
    Serial.println("msg recvd");
    Serial.print("  ID: 0x"); Serial.print(msg.id, HEX);
    Serial.print("  LEN: "); Serial.print(msg.len);
    Serial.print(" DATA: ");
    for ( uint8_t i = 0; i < 8; i++ ) {
      Serial.print(msg.buf[i]); Serial.print(" ");
    }
}

void setup() {
    Serial.begin(115200);
    STM32CANInterfaceInstance::create();
    // call setRecvCallback before init() because of comment in STM32CANInterface
    STM32CANInterfaceInstance::instance().setReceiveCallback(on_recv);
    bool init_ok = STM32CANInterfaceInstance::instance().init(CAN_CONFIG);
    Serial.println(init_ok ? "init ok" : "init not ok");
}

void loop() {
    delay(DELAY);
    CAN_message_t test_msg;
    test_msg.id = MSG_ID;
    test_msg.len = 1;
    test_msg.data[0] = MSG_DATA;
    bool sent = STM32CANInterfaceInstance::instance().write(test_msg.id, test_msg.data, test_msg.len);
    Serial.println(sent ? "sent a can message :)" : "send FAILED (TX FIFO full / no ACK?)");
}
