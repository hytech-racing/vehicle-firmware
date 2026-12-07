#include "RDC_Constants.hpp"

#include <Arduino.h>
#include <FlexCAN_T4.h>

namespace
{
    FlexCAN_T4<CAN1> test_can;
    constexpr uint32_t PING_ID = 0x15;
    constexpr uint32_t PONG_ID = 0x16;
    constexpr uint8_t MARKER = 0x45;
} // namespace

void setup()
{
    Serial.begin(115200);
    test_can.begin();
    test_can.setBaudRate(RDCConstants::DRIVERLESS_CAN_BAUDRATE);
    test_can.enableFIFO();
}

void loop()
{
    static unsigned long last_ping_ms = 0;
    static uint8_t sequence = 0;
    static bool waiting_for_pong = false;

    CAN_message_t frame{};
    if (test_can.readFIFO(frame) && frame.id == PONG_ID && !frame.flags.extended && !frame.flags.remote)
    {
        if (frame.len != 3 || frame.buf[0] != MARKER || frame.buf[2] != static_cast<uint8_t>(frame.buf[0] + frame.buf[1]))
        {
            Serial.println("PONG bad payload/checksum");
        }
        else if (waiting_for_pong && frame.buf[1] == sequence)
        {
            waiting_for_pong = false;
            Serial.print("PONG OK seq=");
            Serial.println(sequence);
        }
    }

    const unsigned long now_ms = millis();
    if (now_ms - last_ping_ms < 1000)
    {
        return;
    }
    last_ping_ms = now_ms;
    if (waiting_for_pong)
    {
        Serial.println("PONG timeout");
    }

    CAN_message_t ping{};
    ping.id = PING_ID;
    ping.len = 3;
    ping.buf[0] = MARKER;
    ping.buf[1] = ++sequence;
    ping.buf[2] = static_cast<uint8_t>(MARKER + sequence);
    waiting_for_pong = test_can.write(ping) > 0;
    Serial.print(waiting_for_pong ? "PING seq=" : "PING TX rejected seq=");
    Serial.println(sequence);
}
