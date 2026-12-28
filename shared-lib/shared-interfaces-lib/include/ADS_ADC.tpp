#include "ADS_ADC.hpp"

template <int NUM_CHANNELS>
ADS_ADC<NUM_CHANNELS>::ADS_ADC(const int spiPinCS, const int spiSpeed, ADCMode_e mode, uint16_t channel_mask, 
                    bool vref_1, uint8_t max_channel, AlarmThreshold_s thresholds[NUM_CHANNELS]) :
            _spiPinCS(spiPinCS),
            _spiSpeed(spiSpeed),
            _mode(mode),
            _channel_mask(channel_mask),
            _vref_1(vref_1),
            _max_channel(max_channel)
        {
            // Alarm threshold values can only occupy 10 bits
            // As the upper 10 bits of ADC output are checked against threshold value
            int max_threshold = (2 ** 10) - 1;
            for (int i = 0; i < NUM_CHANNELS; i++) {
                _thresholds[i].high_threshold = std::min(thresholds[i].high_threshold, max_threshold);
                _thresholds[i].low_threshold  = std::min(thresholds[i].low_threshold, max_threshold);
            }
        };

template <int NUM_CHANNELS>
void ADS_ADC<NUM_CHANNELS>::setMode() {
    if (!initialized) {
        switch (_mode) {
            case ADCMode_e::MANUAL: {
                break;
            }
            case ADCMode_e::AUTO_ONE: {
                SPI.beginTransaction(SPISettings(_spiSpeed, MSBFIRST, SPI_MODE0));
                digitalWrite(_spiPinCS, LOW);
                // ADS79xx needs 16-bit frames, so this is a little more streamlined than doing
                // 2 regular SPI transfers
                SPI.transfer16(AUTO_ONE_PROG_SEQ);
                digitalWrite(_spiPinCS, HIGH);

                // Need 2 consecutive "frames" to program the Auto-1 register
                digitalWrite(_spiPinCS, LOW);
                // Set bitmask of which channels to scan
                SPI.transfer16(_channel_mask);
                break;
            }
            case ADCMode_e::AUTO_TWO: {
                // Enter Auto-2 mode & encode max channel to scan up to
                uint16_t prog_seq = AUTO_TWO_PROG_SEQ | (_max_channel << 6);
                SPI.beginTransaction(SPISettings(_spiSpeed, MSBFIRST, SPI_MODE0));
                digitalWrite(_spiPinCS, LOW);
                SPI.transfer16(prog_seq);
            }
        }
        initialized = true;
    }
}

template <int NUM_CHANNELS>
void ADS_ADC<NUM_CHANNELS>::setRange() {
    if (_vref_1) {
        return;
    } else {
        uint16_t range_2_seq = 0x0840;
        SPI.beginTransaction(SPISettings(_spiSpeed, MSBFIRST, SPI_MODE0));
        digitalWrite(_spiPinCS, LOW);
        SPI.transfer16(range_2_seq);
    }
}

template <int NUM_CHANNELS>
void ADS_ADC<NUM_CHANNELS>::setThresholds() {
    for (int i = 0; i < 4; i++) {
        // Enable ADC to enter alarm programming mode for ith group of channels
        uint16_t threshold_prog_seq = ALARM_THRESH_PROG_SEQ | (i << 12);
        SPI.beginTransaction(SPISettings(_spiSpeed, MSBFIRST, SPI_MODE0));
        digitalWrite(_spiPinCS, LOW);
        SPI.transfer16(threshold_prog_seq);
        digitalWrite(_spiPinCS, HIGH);
        bool high_thresh = true;
        for (int j = 0; j < 4; j++) {
            // Termination bit: terminates programming for this group of channels and moves on to the next
            uint8_t termBit = 1 ? (j == 3) : 0;
            // 0 means this channel's alarm threshold doesn't have to be programmed
            if (_thresholds[4 * i + j].high_threshold) {
                // Program high alarm threshold
                uint16_t alarm_prog_seq = (j << 14) | (1 << 13) | (_thresholds[4 * i + j].high_threshold & 0x08FF);
                digitalWrite(_spiPinCS, LOW);
                SPI.transfer16(alarm_prog_seq);
                digitalWrite(_spiPinCS, HIGH);
            }
            // Program low alarm threshold
            if (_thresholds[4 * i + j].low_threshold) {
                uint16_t alarm_prog_seq = (j << 14) | (termBit << 12) | (_thresholds[4 * i + j].low_threshold & 0x08FF);
                digitalWrite(_spiPinCS, LOW);
                SPI.transfer16(alarm_prog_seq);
                digitalWrite(_spiPinCS, HIGH);
            }
        }
    }   
}
