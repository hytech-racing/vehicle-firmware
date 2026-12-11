#include <Arduino.h>
#include "SharedFirmwareTypes.h"
#include "HT_FDCAN.hpp"

const uint32_t MSG_ID = 0x15;
const uint8_t MSG_DATA = 0x45;

const uint32_t DELAY = 10;

// written but not used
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

// later: make sure CAN interface test env switched to use STM32CANInterface
// instead of Dashboard FDCAN
void setup()
{
    Serial.begin(115200);
    Serial.println("tried setup");
    FDCAN_init();
}

void loop()
{
    delay(DELAY);
    CAN_message_t test_msg;
    test_msg.id = MSG_ID;
    test_msg.len = 1;
    test_msg.buf[0] = MSG_DATA;
    FDCAN_write(test_msg.id, test_msg.buf, test_msg.len);
    Serial.println("testing");
}