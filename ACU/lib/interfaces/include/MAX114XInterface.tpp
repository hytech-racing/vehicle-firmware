#include "MAX114XInterface.hpp"


template <int MAX114X_ADC_NUM_CHANNELS, int MAX114xVersion>
MAX114XInterface<MAX114X_ADC_NUM_CHANNELS, MAX114xVersion>::MAX114XInterface(SPIParams_s spiParams,
                                                                            EventResponder& eventResponder,
                                                                            const int adc_not_shdn_pin,
                                                                            const float scales[MAX114X_ADC_NUM_CHANNELS],
                                                                            const float offsets[MAX114X_ADC_NUM_CHANNELS],
                                                                            const std::array<CHANNEL_TYPE_e, MAX114X_ADC_NUM_CHANNELS / 2>& channelTypes
) : SPIDMAInterface<buffer_size>(spiParams, eventResponder),
    _channelTypes(channelTypes),
    _adc_not_shdn_pin(adc_not_shdn_pin),
    _currentChannel(0)
{
    /* Constructs an AnalogChannel object for each channel of the ADC and sets scales and offsets*/
    for (int i = 0; i < MAX114X_ADC_NUM_CHANNELS; i++)
    {
        MAX114XInterface<MAX114X_ADC_NUM_CHANNELS, MAX114xVersion>::_channels[i] = AnalogChannel();
        this->setChannelScaleAndOffset(i, scales[i], offsets[i]);
    }

    // Returns a compile time error if an incorrect version is given to the interface's template
    static_assert(
        (MAX114xVersion == 6 || MAX114xVersion == 7 || MAX114xVersion == 8 || MAX114xVersion == 9),
        "Invalid MAX114X version number"
    );

    // Channel select codes, page 15 of datasheet
    switch (MAX114xVersion)
    {
        case 6:
        case 7:
        {
            _single_end_channel_to_select_map = {0, 4, 1, 5};
            _differential_pair_to_select_map = {0, 1};
            break;
        }
        case 8:
        case 9:
        {
            _single_end_channel_to_select_map = {0, 4, 1, 5, 2, 6, 3, 7};
            _differential_pair_to_select_map = {0, 1, 2, 3};
            break;
        }
        default:
        {
            break;
        }
    }
}

template <int MAX114X_ADC_NUM_CHANNELS, int MAX114xVersion>
void MAX114XInterface<MAX114X_ADC_NUM_CHANNELS, MAX114xVersion>::init()
{
    // Sets CS to OUTPUT and attaches the DMA completion callback
    this->initDMA();
    digitalWrite(_spiParams.spiPinCS, HIGH);

    pinMode(_adc_not_shdn_pin, OUTPUT);
    digitalWrite(_adc_not_shdn_pin, HIGH);
}

template <int MAX114X_ADC_NUM_CHANNELS, int MAX114xVersion>
void MAX114XInterface<MAX114X_ADC_NUM_CHANNELS, MAX114xVersion>::tick()
{
    if (this->isBusBusy())
    {
        return;
    }

    _sample();
}

template <int MAX114X_ADC_NUM_CHANNELS, int MAX114xVersion>
void MAX114XInterface<MAX114X_ADC_NUM_CHANNELS, MAX114xVersion>::transferComplete()
{
    // CS high, end the transaction on this device's bus, release the bus
    SPIDMAInterface<buffer_size>::transferComplete();

    // First two bits of b1 are filler
    uint8_t b1 = _rxBuffer[1];
    uint8_t b2 = _rxBuffer[2];

    uint16_t value = ((b1 & 0x3F) << 8) | (b2 & 0xFF);

    /**
     * Stores return bytes (14 bit ADC conversion) in lastSample member of analog channel class corresponding to the channel.
     * FOR DIFFERENTIAL: data for the pair is stored in the lower of the two channels.
     */
    MAX114XInterface<MAX114X_ADC_NUM_CHANNELS, MAX114xVersion>::_channels[_currentChannel].lastSample = value;

    // Increments channel ID if the pair is differential or inverse differential
    CHANNEL_TYPE_e channelType = _channelTypes[_currentChannel / 2];
    if (channelType == CHANNEL_TYPE_e::DIFFERENTIAL || channelType == CHANNEL_TYPE_e::INV_DIFFERENTIAL)
    {
        _currentChannel++;
        MAX114XInterface<MAX114X_ADC_NUM_CHANNELS, MAX114xVersion>::_channels[_currentChannel].lastSample = value;
    }
    _currentChannel++;

    this->_convert();
}

template <int MAX114X_ADC_NUM_CHANNELS, int MAX114xVersion>
uint16_t MAX114XInterface<MAX114X_ADC_NUM_CHANNELS, MAX114xVersion>::getLastSampleRaw(int index) const
{
    return static_cast<uint16_t>(this->data.conversions[index].raw);
}

template <int MAX114X_ADC_NUM_CHANNELS, int MAX114xVersion>
float MAX114XInterface<MAX114X_ADC_NUM_CHANNELS, MAX114xVersion>::getLastSampleConverted(int index) const
{
    return this->data.conversions[index].conversion;
}

template <int MAX114X_ADC_NUM_CHANNELS, int MAX114xVersion>
void MAX114XInterface<MAX114X_ADC_NUM_CHANNELS, MAX114xVersion>::_sample()
{
    uint8_t command;
    uint8_t selectNumber;

    // Resets loop after last channel is reached
    if (_currentChannel == MAX114X_ADC_NUM_CHANNELS)
    {
        _currentChannel = 0;
    }

    /**
     * Creates variable corresponding to the current channels channelType (Single, Differential, Inverse Differential) using the
     * array input by the user. The index is divided by 2 since there is one channelType enum corresponding to each pair of channels
     */
    CHANNEL_TYPE_e channelType = _channelTypes[_currentChannel / 2];

    switch (channelType)
    {
        case CHANNEL_TYPE_e::SINGLE:
        {
            // The channel selection bits for single mode follows this array
            selectNumber = (_single_end_channel_to_select_map[_currentChannel]);
            break;
        }
        case CHANNEL_TYPE_e::DIFFERENTIAL:
        {
            // Pair code for even channel +, odd channel -
            selectNumber = _differential_pair_to_select_map[_currentChannel / 2];
            break;
        }
        case CHANNEL_TYPE_e::INV_DIFFERENTIAL:
        {
            // Same pair code with SEL2 set: even channel -, odd channel +
            selectNumber = _differential_pair_to_select_map[_currentChannel / 2] | DIFFERENTIAL_INVERT_BIT;
            break;
        }
        case CHANNEL_TYPE_e::NOT_USED:
        {
            /// @warning assumes that the channels not being used is in pairs
            _currentChannel += 2;
            return;
        }
    }

    // Create command byte to send to ADC (pg 14)
    command =   (0x01 << 7) |                                                   // start bit
                ((selectNumber & 0x7) << 4) |                                   // channel number
                ((channelType == CHANNEL_TYPE_e::SINGLE ? 0x01 : 0x00) << 3) |  // single(1) or differential(0)
                (0x01 << 2) |                                                   // unipolar or !bipolar
                (0x01 << 1) |                                                   // external clock mode
                (0x01);                                                         // ^

    // Bytes 1-2 stay 0 so the ADC can clock out the result without seeing a new start bit
    _txBuffer.fill(0);
    _txBuffer[0] = command;

    // Begins the transaction, pulls CS low and starts the non-blocking DMA transfer
    this->transfer();
}