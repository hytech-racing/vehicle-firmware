#include <Arduino.h>
#include "SharedFirmwareTypes.h"
#include "HT_FDCAN.hpp"
#include "SysClock_Config.h" // Dashboard clock setup: turns on the 25 MHz HSE crystal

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
    // SysClock_Config.h feeds FDCAN from PLL2Q (50 MHz), which is 1 Mbit/s with HT_FDCAN's timing.
    // Use HSE (25 MHz) instead: 25 MHz / 1 / (1 + 42 + 7) = 500 kbit/s, same as the PDB.
    RCC_PeriphCLKInitTypeDef can_clock = {};
    can_clock.PeriphClockSelection = RCC_PERIPHCLK_FDCAN;
    can_clock.FdcanClockSelection = RCC_FDCANCLKSOURCE_HSE;
    HAL_RCCEx_PeriphCLKConfig(&can_clock);

    int init_ok = FDCAN_init();
    Serial.println(init_ok ? "tried setup: CAN init OK" : "tried setup: CAN init FAILED");
}

void loop()
{
    delay(DELAY);
    CAN_message_t test_msg;
    test_msg.id = MSG_ID;
    test_msg.len = 1;
    test_msg.data[0] = MSG_DATA;
    int sent = FDCAN_write(test_msg.id, test_msg.data, test_msg.len);
    Serial.println(sent ? "testing: sent" : "testing: send FAILED (TX FIFO full / no ACK?)");
}