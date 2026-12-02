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

#include <Arduino.h>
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
 * IMPORTANT - must call SPI.begin() once and only once before instantiating any MCP_ADC object!!
 * @param MAX114X_ADC_NUM_CHANNELS number of channels for the ADC
 * @param MAX114xVersion 6, 7, 8, or 9, corresponding to the MAX1146, MAX1147, MAX1148, and MAX1149 ADCs
 */
template <int MAX114X_ADC_NUM_CHANNELS, int MAX114xVersion>
class MAX114XInterface : public AnalogMultiSensor<MAX114X_ADC_NUM_CHANNELS>
{
  public:
    constexpr static size_t buffer_size = 3;

    /* Constructors */
    /**
     * Constructs a MAX114X ADC interface of the specified ADC model, number of channels, and channel types.
     * @param channelTypes Constructs an array of channel types (Single, Differential, Inverse Differential) that is half the length of the ADC's channels. This
     * is because each element of the array corresponds to a pair of channels.
     */
    MAX114XInterface(
        int spiPinCS,
        const int adc_not_shdn_pin,
        const int spiSpeed,
        const float scales[MAX114X_ADC_NUM_CHANNELS],
        const float offsets[MAX114X_ADC_NUM_CHANNELS],
        const std::array<CHANNEL_TYPE_e, MAX114X_ADC_NUM_CHANNELS / 2>& channelTypes);

    /* Functions */
    /**
     * @brief Initialize pins particularly CS and ADC_!SHDN
     */
    void init();

    /**
     * Calls sample() and convert(). After calling tick(), this MCP_ADC's data can be accessed using the get() command.
     */
    void tick() override;

    /**
     * Gets raw 14 bit value of a channel for a sample
     */
    uint16_t get_last_sample_raw(int index) const;

    /**
     * Gets real value (current/voltage) of a channel for a sample
     */
    float get_last_sample_converted(int index) const;

  private:
    /**
     * Channel configuration is defined per channel pair (two physical channels).
     * This array stores the channel type for each pair of channels in the ADC.
     * Each pair may be configured as SINGLE, DIFFERENTIAL, or INV_DIFFERENTIAL as defined in the enclosed enum.
     * SINGLE indicates both channels in the pair are single-ended inputs and operate separately.
     */
    const std::array<CHANNEL_TYPE_e, MAX114X_ADC_NUM_CHANNELS / 2> _channelTypes;

    const int _spiPinCS;
    const int _adc_not_shdn_pin;
    const int _spiSpeed;
    int _currentChannel;

    bool _dma_busy;
#ifdef ARDUINO
    EventResponder _spi_event;
#endif

    std::array<uint8_t, buffer_size> _tx_buf;
    std::array<uint8_t, buffer_size> _rx_buf;

    /**
     * The select bits for single-ended channels are all over the place and do not follow a logical mapping.
     * This array stores the specific single-ended select-bit mapping for each channel as defined in the datasheet.
     */
    std::array<uint8_t, MAX114X_ADC_NUM_CHANNELS> _single_end_channel_to_select_map;

    /**
     * Samples the MCP_ADC over SPI. Samples all eight channels and, in accordance with the AnalogMultiSensor's function
     * contract, stores the raw sampled values into each AnalogChannel's lastSample instance variable.
     */
    void _sample() override;

    /**
     * Callback function for DMA SPI reads
     */
    void _dma_callback();
};

template <int MAX114X_ADC_NUM_CHANNELS, int MAX114xVersion>
using MAX114XInterfaceInstance = etl::singleton<MAX114XInterface<MAX114X_ADC_NUM_CHANNELS, MAX114xVersion>>;

#include "MAX114XInterface.tpp"

#endif /* MAX114X_INTERFACE */
