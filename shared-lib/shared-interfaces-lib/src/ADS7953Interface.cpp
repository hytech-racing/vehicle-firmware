// Teensy only: every .cpp in shared-interfaces-lib/src is also compiled for the STM32 boards,
// which have no EventResponder or Teensy DMA SPI.
#if defined(TEENSYDUINO)

#include "ADS7953Interface.hpp"

void ADS7953::init()
{
    this->initDMA();
    digitalWrite(_spiParams.spiPinCS, HIGH);

    _transferFrameBlocking(ads7953_frames::PROGRAM_REG_DI15_12 | (static_cast<uint16_t>(_lastChannel) << ads7953_frames::PROGRAM_REG_LAST_CHANNEL_SHIFT)); // set last channel
    _transferFrameBlocking(ads7953_frames::MODE_CONTROL_REG_FRAME); // switch to Auto-2, reset counter to channel 0, hardcoded 0 - 5 V range

    // Every sweep frame from here on is "continue in current mode".
    this->_txBuffer = {static_cast<uint8_t>(ads7953_frames::CONTINUE_OPERATION >> 8), static_cast<uint8_t>(ads7953_frames::CONTINUE_OPERATION & 0xFF)};
}

void ADS7953::tick()
{
    if (this->isBusBusy())
    {
        return;
    }

    if (_isSweepComplete)
    {
        this->_convert();
        _isSweepComplete = false;
    }

    _sample();
}


void ADS7953::transferComplete()
{
    // Raises CS and releases the bus. Nothing in the main loop can grab the bus before the
    // next transfer() below, because this runs in interrupt context.
    SPIDMAInterface<2>::transferComplete();

    const uint8_t channel = this->_rxBuffer[0] >> 4; // DO15-12
    const uint16_t value = (static_cast<uint16_t>(this->_rxBuffer[0] & 0x0F) << 8) | this->_rxBuffer[1]; // DO11-00
    this->_channels[channel].lastSample = value;

    _framesRemaining = _framesRemaining - 1;
    if (_framesRemaining > 0)
    {
        if (!this->transfer())
        {
            _framesRemaining = 0; // should not happen; next tick() starts a fresh sweep
        }
        return;
    }

    _isSweepComplete = true;
    _sweepCount = _sweepCount + 1;
}

void ADS7953::_sample()
{
    if (_framesPerSweep == 0)
    {
        return;
    }

    _framesRemaining = _framesPerSweep;
    if (!this->transfer())
    {
        _framesRemaining = 0;
    }
}

uint16_t ADS7953::_transferFrameBlocking(uint16_t frame)
{
    _spiParams.spiBus.beginTransaction(SPISettings(_spiParams.spiSpeed, _spiParams.bitOrder, _spiParams.dataMode));
    digitalWrite(_spiParams.spiPinCS, LOW);
    const uint16_t reply = _spiParams.spiBus.transfer16(frame);
    digitalWrite(_spiParams.spiPinCS, HIGH);
    _spiParams.spiBus.endTransaction();
    delayMicroseconds(1); // CS high time between frames (min 20 ns)
    return reply;
}

#endif // TEENSYDUINO
