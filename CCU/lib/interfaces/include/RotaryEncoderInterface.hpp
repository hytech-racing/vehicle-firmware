#ifndef ROTARYENCODERINTERFACE_H
#define ROTARYENCODERINTERFACE_H

/* ETL Library */
#include <etl/singleton.h>

/* External Includes */
#include "SharedFirmwareTypes.h"

/* Local Interface Includes */
#include "ButtonInterface.hpp"

using pin = uint8_t;


namespace default_encoder_params
{
    constexpr float INIT_ENCODER_VALUE = 30.F;
    constexpr float MAX_VALUE = 100.F;
    constexpr float MIN_VALUE = 0.F;

    constexpr float STEP_SIZE = 1.F;
    constexpr uint8_t INIT_ENCODING = 0b00;

    // Valid quadrature transition keys.
    //
    // transition = (last_encoded << 2) | new_encoded
    //
    // encoded = (A << 1) | B
    //
    // For one direction:
    // 11 -> 01 -> 00 -> 10 -> 11
    //
    // For the other direction:
    // 11 -> 10 -> 00 -> 01 -> 11

    constexpr uint8_t CW_1 = 0b1101;
    constexpr uint8_t CW_2 = 0b0100;
    constexpr uint8_t CW_3 = 0b0010;
    constexpr uint8_t CW_4 = 0b1011;

    constexpr uint8_t CCW_1 = 0b1110;
    constexpr uint8_t CCW_2 = 0b1000;
    constexpr uint8_t CCW_3 = 0b0001;
    constexpr uint8_t CCW_4 = 0b0111;

    // 4 valid transitions per full encoder detent/click.
    constexpr int TRANSITIONS_PER_DETENT = 4;
} // namespace default_encoder_params

/**
 * @brief What the encoder is currently adjusting. Pressing the encoder switch cycles through these.
 */
enum class EncoderMode_e : uint8_t
{
    CURRENT_SCALAR = 0, // CC current scalar, percent
    CV_TARGET,          // CV target pack voltage, volts
    NUM_MODES
};

/**
 * @brief Value, limits, and step for one encoder mode. Saved/restored when switching modes.
 */
struct EncoderModeConfig_s
{
    float value;
    float min_value;
    float max_value;
    float step;
};

struct RotaryEncoderPinout_s
{
    pin enc_switch_pin;
    pin enc_a_pin;
    pin enc_b_pin;
};

struct RotaryEncoderState_s
{
    volatile float encoder_value = default_encoder_params::INIT_ENCODER_VALUE;

    float max_value = default_encoder_params::MAX_VALUE;
    float min_value = default_encoder_params::MIN_VALUE;
    float step = default_encoder_params::STEP_SIZE;

    volatile uint8_t last_encoded = default_encoder_params::INIT_ENCODING;

    // Accumulates valid quadrature transitions.
    // +4 means one clockwise detent.
    // -4 means one counter-clockwise detent.
    volatile int transition_accumulator = 0;
};

class RotaryEncoderInterface
{
  public:
    RotaryEncoderInterface(RotaryEncoderPinout_s pinout, EncoderModeConfig_s cv_target_config, RotaryEncoderState_s state = RotaryEncoderState_s{})
        : _pinout(pinout), _state(state), _enc_switch_button(pinout.enc_switch_pin), _mode(EncoderMode_e::CURRENT_SCALAR)
    {
        _mode_configs[static_cast<size_t>(EncoderMode_e::CURRENT_SCALAR)] = {state.encoder_value, state.min_value, state.max_value, state.step};
        _mode_configs[static_cast<size_t>(EncoderMode_e::CV_TARGET)] = cv_target_config;
    }

    void init();

    /**
     * @note Call this from the main loop
     *       Encoder movement is handled by interrupts
     *       Button debounce/state is still handled here
     */
    void tick(unsigned long current_millis);

    float getValue() const;

    void setValue(float value);

    void setLimits(float min_value, float max_value);

    void setStep(float step);

    bool isSwitchPressed();

    bool isSwitchReleased();

    bool isSwitchHeld();

    /**
     * @brief Saves the active mode's value and switches to the next mode, loading its value, limits, and step
     */
    void cycleMode();

    EncoderMode_e getMode() const { return _mode; }

    /**
     * @brief Short display name for the active mode
     */
    const char* getModeName() const;

    /**
     * @brief Value for a specific mode: the live encoder value if that mode is active, otherwise its saved value
     */
    float getModeValue(EncoderMode_e mode) const;

  private:
    RotaryEncoderPinout_s _pinout;
    RotaryEncoderState_s _state;
    ButtonInterface _enc_switch_button;
    EncoderMode_e _mode;
    EncoderModeConfig_s _mode_configs[static_cast<size_t>(EncoderMode_e::NUM_MODES)];

    // This implementation supports one active encoder instance.
    // That is fine for your current use case.
    static RotaryEncoderInterface* _active_instance;

    static void _ISRHandler();

    uint8_t _readEncoded() const;

    void _updateEncoderFromISR();

    void _applyTransitionDeltaFromISR(int delta);

    void _incrementFromISR();

    void _decrementFromISR();

    float _clamp(float value) const;
};

using RotaryEncoderInterfaceInstance = etl::singleton<RotaryEncoderInterface>;

#endif
