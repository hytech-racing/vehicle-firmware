#ifndef MAX114X_INTERFACE_HPP
#define MAX114X_INTERFACE_HPP

/**
 * MAX1146-MAX1149 14-bit SPI ADC driver
 *
 * Channels are measured either single-ended (relative to COM) or as a differential pair.
 *
 * COM (Common Input, pin 9):
 *  - Shared shared reference ("negative") input for all single-ended channels.
 *  - COM is not used in differential mode
 *  - COM is wired to GND, thus all readings are just voltage relative to ground.
 *
 * SSTRB (Serial Strobe output, pin 16):
 *  A status pin that tells the host where the conversion is.
 *  - External clock mode (what we use): after the last bit of the control byte, SSTRB pulses high for two SCLK
 *    periods, then the 14 result bits are sent from the ADC to teensy on the next 14 SCLK falling edges.
 *  - This driver uses external clock mode, where the conversion timing is fixed by teensy SCLK, so it
 *    never needs to read SSTRB.=
 *
 * !SHDN (Active-Low Shudtdown Input, pin 10):
 *   - Active-low shutdown input. Must be held HIGH for the ADC to run.
 */

/* External Includes */
#include "AnalogSensorsInterface.hpp"
#include "SPI_DMA.hpp"

#include <Arduino.h>
#include <EventResponder.h>
#include <SPI.h>
#include <array>


/**
 * @brief Enum representing the different channel configurations in MAX114X ADCs
 * @note Channel Pairs: (CH0/CH1, CH2/CH3, CH4/CH5, CH6/CH7)
 */
enum class CHANNEL_TYPE_e
{
    SINGLE,           // both channels of the pair are single-ended, measured against COM
    DIFFERENTIAL,     // +- differential pair: even channel +, odd channel -
    INV_DIFFERENTIAL, // -+ differential pair: even channel -, odd channel +
    NOT_USED,         // pair is skipped by _sample(), not a datasheet mode
};

/**
 * The MAX114X_ADC is a concrete subclass of the AnalogMultiSensor parent class. This allows
 * for SPI communication with any version of the MAX114X_ADC, which can be a 4-channel or 8-channel sensor.
 * SPI transfers use the shared SPIDMAInterface: each tick() starts a non-blocking
 * DMA transfer for one channel, and transferComplete() stores the result when it finishes.
 * @param MAX114X_ADC_NUM_CHANNELS number of channels for the ADC
 * @param MAX114xVersion 6, 7, 8, or 9, corresponding to the MAX1146, MAX1147, MAX1148, and MAX1149 ADCs
 */
template <int MAX114X_ADC_NUM_CHANNELS, int MAX114xVersion>
class MAX114XInterface : public SPIDMAInterface<3>, public AnalogMultiSensor<MAX114X_ADC_NUM_CHANNELS>
{
  public:
    // One conversion = 3 bytes: [control byte][2 filler bits + D13-D8][D7-D0]
    constexpr static size_t buffer_size = 3;

    /* Constructors */
    /**
     * Constructs a MAX114X ADC interface of the specified ADC model, number of channels, and channel types.
     * @param spiParams CS pin, SPI speed and bus (SPI0 on ACU)
     * @param eventResponder EventResponder owned by the caller, used for the DMA completion callback
     * @param channelTypes Constructs an array of channel types (Single, Differential, Inverse Differential) that is
     *                     half the length of the ADC's channels. This is because each element of the array corresponds
     *                     to a pair of channels.
     */
    MAX114XInterface(
        SPIParams_s spiParams,
        EventResponder& eventResponder,
        const int adc_not_shdn_pin,
        const float scales[MAX114X_ADC_NUM_CHANNELS],
        const float offsets[MAX114X_ADC_NUM_CHANNELS],
        const std::array<CHANNEL_TYPE_e, MAX114X_ADC_NUM_CHANNELS / 2>& channelTypes);

    /**
     * @brief Initialize DMA, CS and ADC_!SHDN
     */
    void init();

    /**
     * @brief Called from the DMA interrupt when a transfer finishes. Releases the bus,
     *        then decodes and stores the result for the current channel.
     * @note Runs in INTERRUPT context.
     */
    void transferComplete() override;

    /**
     * @brief Calls sample() and convert()
     */
    void tick() override;

    /**
     * Gets raw 14 bit value of a channel for a sample
     */
    uint16_t getLastSampleRaw(int index) const;

    /**
     * Gets real value (current/voltage) of a channel for a sample
     */
    float getLastSampleConverted(int index) const;

  private:

    const int _adc_not_shdn_pin;

    // written in transferComplete() (interrupt) and read in _sample() (main loop)
    volatile int _currentChannel;

    /**
     * Channel configuration is defined per channel pair (two physical channels).
     * This array stores the channel type for each pair of channels in the ADC.
     */
    const std::array<CHANNEL_TYPE_e, MAX114X_ADC_NUM_CHANNELS / 2> _channelTypes;

    /**
     * Single-ended channel select codes (SEL2:SEL0), datasheet page 15.
     * Index = channel number, value = code to put in the control byte.
     */
    std::array<uint8_t, MAX114X_ADC_NUM_CHANNELS> _single_end_channel_to_select_map;

    /**
     * Differential pair select codes (SEL2:SEL0), datasheet page 15.
     * Index = pair number (channel / 2), value = code for normal polarity (even channel +, odd channel -):
     */
    std::array<uint8_t, MAX114X_ADC_NUM_CHANNELS / 2> _differential_pair_to_select_map;

    // SEL2 bit: swaps IN+/IN- of a differential pair
    static constexpr uint8_t DIFFERENTIAL_INVERT_BIT = 0b100;

    /**
     * Starts the read of ONE channel (_currentChannel) and returns without waiting for it.
     * The result is stored in the channel's lastSample later in transferComplete().
     */
    void _sample() override;
};

template <int MAX114X_ADC_NUM_CHANNELS, int MAX114xVersion>
using MAX114XInterfaceInstance = etl::singleton<MAX114XInterface<MAX114X_ADC_NUM_CHANNELS, MAX114xVersion>>;

#include "MAX114XInterface.tpp"

#endif /* MAX114X_INTERFACE */
