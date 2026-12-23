#ifndef ADS7953_HPP
#define ADS7953_HPP

/**
 * ADS7953 - non-blocking DMA driver for the TI ADS7953 ADC. Used by CB + VCR.
 *
 * Mode selection: This driver uses Auto-2
 *  - Manual: every frame 'master' writes the address of the next channel to sample.
 *  - Auto-1: 'master' must pre-program what channels to read. After that, the
 *    chip steps through only the enabled channels in ascending order and wraps around.
 *  - Auto-2: 'master' must pre-program a "last channel" N. The chip then steps through
 *    channels 0..N and wraps around. Simpler to set up then Auto-1, but it can't skip/select channels.
 *
 * Frame format (MSB first, SPI mode 0, CS high between frames >= 20 ns):
 *   SDI: DI15-12 mode, DI11 enable programming, DI10 reset counter, DI06 input range,
 *        DI05 power down, DI04 SDO shows channel address (0) or GPIO (1), DI03-00 GPIO
 *   SDO: DO15-12 channel address, DO11-00 conversion result (straight binary)
 *
 * NOTE: call SPI.begin() (or SPI1.begin()) once before init(). Several devices can share
 *       one SPI bus: tick() does nothing while any of them is mid-transfer (see isBusBusy()).
 */

#include "AnalogSensorsInterface.hpp"
#include "SPI_DMA.hpp"
#include <EventResponder.h>

namespace ads7953_defaults_parameters
{
    constexpr const int NUM_CHANNELS = 16;
    constexpr const int SPI_SPEED = 4'000'000;      // chip max is 20 MHz
    constexpr const uint8_t LAST_CHANNEL = 15;      // scan channels 0..15
}; // namespace ads7953_defaults

namespace ads7953_frames // for Auto2 Mode Only
{
    // Mode Control Register frame
    //   0x3C40 = 0011 1 1 000 1 0 0 0000
    //            |    | | |   | | | '--- DI03-00 = 0000: GPIO data (GPIO not used)
    //            |    | | |   | | '----- DI04    = 0: SDO DO15-12 = channel address
    //            |    | | |   | '------- DI05    = 0: normal operation (no power down)
    //            |    | | |   '--------- DI06    = 1: 0 to 2 x VREF (0 - 5 V) input range
    //            |    | | '------------- DI09-07 = 000: don't care
    //            |    | '--------------- DI10    = 1: reset channel counter to CH0
    //            |    '----------------- DI11    = 1: allow DI10-00 to be programmed in this frame
    //            '---------------------- DI15-12 = 0011: Auto-2 mode
    constexpr uint16_t MODE_CONTROL_REG_FRAME = 0x3C40;

    // Program Register frame
    //   0x9000 = 1001 00 aaaa 000000
    //            |    |  |    '--- DI05-00 = don't care
    //            |    |  '-------- DI09-06 = aaaa: last channel in the scan (set from lastChannel)
    //            |    '----------- DI11-10 = don't care
    //            '---------------- DI15-12 = 1001: select Auto-2 program register
    constexpr uint16_t PROGRAM_REG_DI15_12 = 0x9000;
    constexpr uint8_t PROGRAM_REG_LAST_CHANNEL_SHIFT = 6; // aaaa starts at DI06

    // Continued Operation frame
    //   0x0000 = 0000 000000000000
    //            |    '--- DI11-00
    //            '-------- DI15-12 = 0000: keep current mode and settings (Auto-2 keeps stepping channels)
    constexpr uint16_t CONTINUE_OPERATION = 0x0000;

}; // namespace ads7953_frames

class ADS7953 : public SPIDMAInterface<2>, public AnalogMultiSensor<ads7953_defaults_parameters::NUM_CHANNELS>
{
  public:
    /**
     * @param spiParams SPI pins/speed/bus. dataMode must be SPI_MODE0 and bitOrder MSBFIRST.
     * @param eventRef EventResponder used for the DMA completion callback
     * @param scales array of per-channel scales, size 16 (index = channel number)
     * @param offsets array of per-channel offsets, size 16 (index = channel number)
     * @param lastChannel the chip scans channels 0..lastChannel (clamped to 15)
     */
    ADS7953(
        SPIParams_s spiParams,
        EventResponder& eventRef,
        const float scales[ads7953_defaults_parameters::NUM_CHANNELS],
        const float offsets[ads7953_defaults_parameters::NUM_CHANNELS],
        uint8_t lastChannel = ads7953_defaults_parameters::LAST_CHANNEL
    ) : SPIDMAInterface<2>(spiParams, eventRef),
        _lastChannel(lastChannel < ads7953_defaults_parameters::NUM_CHANNELS ? lastChannel : ads7953_defaults_parameters::NUM_CHANNELS - 1),
        _framesPerSweep(_lastChannel + 1),
        _framesRemaining(0),
        _isSweepComplete(false),
        _sweepCount(0)
    {
        for (int i = 0; i < ads7953_defaults_parameters::NUM_CHANNELS; i++)
        {
            this->setChannelScaleAndOffset(i, scales[i], offsets[i]);
        }
    }

    /**
     * @brief Sets up DMA and programs the chip into Auto-2 mode.
     */
    void init();

    /**
     * @brief Converts the last finished sweep (if any) and starts the next sweep. Returns early
     *        while the bus is busy. After calling tick(), this ADC's data can be accessed using get().
     */
    void tick() override;

    /**
     * @brief Called in INTERRUPT context when a frame finishes. Stores the result by its channel
     *        address and starts the next frame until the sweep is done.
     */
    void transferComplete() override;

    /**
     * @return Number of full sweeps finished since init(). Can be used to check the ADC is alive.
     */
    uint32_t getSweepCount() const { return _sweepCount; }

  protected:
    /**
     * @brief Starts a sweep of _framesPerSweep DMA frames.
     */
    void _sample() override;

  private:
    const uint8_t _lastChannel;
    const uint8_t _framesPerSweep;

    volatile uint8_t _framesRemaining;
    volatile bool _isSweepComplete;
    volatile uint32_t _sweepCount;

    /**
     * @brief Sends one 16-bit frame with blocking SPI (only used in init()).
     * @return The 16-bit word the chip sent back in the same frame.
     */
    uint16_t _transferFrameBlocking(uint16_t frame);
};

#endif // ADS7953_HPP
