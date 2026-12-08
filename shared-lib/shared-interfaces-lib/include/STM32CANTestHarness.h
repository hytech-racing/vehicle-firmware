#ifndef STM32_CAN_TEST_HARNESS_H
#define STM32_CAN_TEST_HARNESS_H

/**
 * @brief Barebones CAN bring-up test for the STM32H7 boards (Dashboard, PDB), shared by their main_can_test.cpp.
 *        The STM32 counterpart of CANTestHarness.h (Teensy).
 *
 * Every SEND_PERIOD_MS each board sends one 8-byte frame on its own TX ID:
 *   byte 0     = MAGIC (which board sent it)
 *   bytes 1-2  = 16-bit counter (little endian), +1 per frame
 *   bytes 3-7  = random junk
 * Every frame received is printed over USB serial, along with a running count of frames that went missing
 * (gaps in the other board's counter) and the FDCAN TX/RX error counters.
 *
 * @note Needs -D HT_USE_SHARED_STM32_CAN, since it uses the shared STM32CANInterface driver.
 * @note The receive callback runs in interrupt context, so it only copies the frame; printing happens in loop().
 */

#if defined(ARDUINO_ARCH_STM32)

#include <Arduino.h>
#include "STM32_CANInterface.hpp"


class STM32CANTestHarness
{
  public:
    static constexpr uint32_t SEND_PERIOD_MS = 500;

    /**
     * @param config  the board's CAN config (peripheral, pins, clock, bit timing)
     * @param tx_id   the ID this board sends on
     * @param magic   byte 0 of every frame this board sends, so the other side can tell who sent it
     * @param name    printed in the serial output, e.g. "PDB"
     */
    static void setup(const STM32CANConfig_s& config, uint32_t tx_id, uint8_t magic, const char* name)
    {
        _tx_id = tx_id;
        _magic = magic;
        _name = name;

        Serial.begin(115200);
        randomSeed(micros());

        STM32CANInterfaceInstance::create();
        STM32CANInterfaceInstance::instance().setReceiveCallback(&_onReceive);
        _init_ok = STM32CANInterfaceInstance::instance().init(config);
    }

    static void loop()
    {
        const uint32_t now = millis();
        if (now - _last_send_ms >= SEND_PERIOD_MS)
        {
            _last_send_ms = now;
            _send();
            _printStatus();
        }
        _printReceived();
    }

  private:
    // Last frame copied out by the receive interrupt
    static inline volatile bool _have_rx = false;
    static inline CAN_message_t _rx_msg = {};
    static inline volatile uint32_t _rx_total = 0;

    static inline uint32_t _tx_id = 0;
    static inline uint8_t _magic = 0;
    static inline const char* _name = "";
    static inline bool _init_ok = false;
    static inline uint32_t _last_send_ms = 0;
    static inline uint16_t _tx_counter = 0;
    static inline uint32_t _tx_ok = 0;
    static inline uint32_t _tx_fail = 0;

    // Gap tracking on the other board's counter
    static inline bool _have_last_counter = false;
    static inline uint16_t _last_counter = 0;
    static inline uint32_t _missed = 0;

    static void _onReceive(const CAN_message_t& msg)
    {
        _rx_msg = msg;
        _rx_msg.buf = _rx_msg.data;
        _rx_total = _rx_total + 1;
        _have_rx = true;
    }

    static void _send()
    {
        uint8_t data[8];
        data[0] = _magic;
        data[1] = static_cast<uint8_t>(_tx_counter & 0xFF);
        data[2] = static_cast<uint8_t>(_tx_counter >> 8);
        for (uint8_t i = 3; i < 8; i++)
        {
            data[i] = static_cast<uint8_t>(random(0, 256));
        }

        if (STM32CANInterfaceInstance::instance().write(_tx_id, data, sizeof(data)))
        {
            _tx_ok++;
        }
        else
        {
            _tx_fail++;
        }
        _tx_counter++;
    }

    static void _printReceived()
    {
        if (!_have_rx)
        {
            return;
        }

        // Copy with interrupts off so the ISR can't overwrite it halfway
        noInterrupts();
        const CAN_message_t msg = _rx_msg;
        _have_rx = false;
        interrupts();

        const uint16_t counter = static_cast<uint16_t>(msg.data[1] | (msg.data[2] << 8));
        if (_have_last_counter)
        {
            _missed += static_cast<uint16_t>(counter - _last_counter - 1);
        }
        _last_counter = counter;
        _have_last_counter = true;

        Serial.print("[");
        Serial.print(_name);
        Serial.print("] RX  ID: 0x");
        Serial.print(msg.id, HEX);
        Serial.print("  LEN: ");
        Serial.print(msg.len);
        Serial.print("  DATA:");
        for (uint8_t i = 0; i < msg.len && i < 8; i++)
        {
            Serial.print(" ");
            if (msg.data[i] < 0x10)
            {
                Serial.print("0");
            }
            Serial.print(msg.data[i], HEX);
        }
        Serial.print("  counter: ");
        Serial.println(counter);
    }

    static void _printStatus()
    {
        FDCAN_ErrorCountersTypeDef errors = {};
        HAL_FDCAN_GetErrorCounters(STM32CANInterfaceInstance::instance().getHandle(), &errors);

        Serial.print("[");
        Serial.print(_name);
        Serial.print("] init: ");
        Serial.print(_init_ok ? "OK" : "FAILED");
        Serial.print("  TX ID 0x");
        Serial.print(_tx_id, HEX);
        Serial.print(" ok/fail: ");
        Serial.print(_tx_ok);
        Serial.print("/");
        Serial.print(_tx_fail);
        Serial.print("  RX total: ");
        Serial.print(_rx_total);
        Serial.print("  missed: ");
        Serial.print(_missed);
        Serial.print("  TEC/REC: ");
        Serial.print(errors.TxErrorCnt);
        Serial.print("/");
        Serial.println(errors.RxErrorCnt);
    }
};

#endif // ARDUINO_ARCH_STM32

#endif // STM32_CAN_TEST_HARNESS_H
