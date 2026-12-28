#ifndef ADS_ADC_HPP_

#define ADS_ADC_HPP_

#include "SharedFirmwareTypes.h"
#include "AnalogSensorsInterface.hpp"
#include <SPI.h>

// bits 15..12 = 1000 enables device to go into auto-1 programming seq.
const uint16_t AUTO_ONE_PROG_SEQ = 0x8000;
const uint16_t AUTO_TWO_PROG_SEQ = 0x3000;
const uint16_t ALARM_THRESH_PROG_SEQ = 0xD000;

typedef enum {
    MANUAL,
    AUTO_ONE,
    AUTO_TWO
} ADCMode_e;

typedef struct {
    uint16_t high_threshold;
    uint16_t low_threshold;
} AlarmThreshold_s;

template <int NUM_CHANNELS> 
class ADS_ADC : AnalogMultiSensor<NUM_CHANNELS> {
    public:
        // constructor 
        ADS_ADC(
            const int spiPinCS, 
            const int spiSpeed, 
            ADCMode_e mode, 
            uint16_t channel_mask, 
            bool vref_1, 
            uint8_t max_channel, 
            AlarmThreshold_s thresholds[NUM_CHANNELS]);

        // set mode
        void setMode();

        // set range
        void setRange();

        // set threshold
        void setThresholds();

        // set GPIOs

        // tick

        // sample
        
    private:
        bool initialized = false;
        const int _spiPinCS;
        const int _spiSpeed;
        ADCMode_e _mode = MANUAL;
        uint16_t _channel_mask;
        const bool _vref_1 = true;
        uint8_t _max_channel;
        AlarmThreshold_s _thresholds[NUM_CHANNELS];

};

#include "ADS_ADC.tpp"

#endif // ADS_ADC_HPP_
