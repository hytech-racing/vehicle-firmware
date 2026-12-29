#ifndef MCP23017_INTERFACE_HPP
#define MCP23017_INTERFACE_HPP

#include "IOExpanderInterface.h"
#include <MCP23017.h>

/**
 * NOTE: The MCP23017 IO expander is physically located on Dashboard, not on VCF.
 * A jumper on the Dashboard board selects which MCU controls its I2C bus:
 * the Dashboard STM (normal) or VCF through the harness.
 * Only use this interface on VCF when the jumper is set to VCF. Otherwise isConnected() can stay false.
 */
class MCP23017Interface : public IOExpanderInterface
{
  public:
    MCP23017Interface(TwoWire& wire, IOExpanderParams_s params)
        : _wire(wire),
          _params(params),
          _io_expander(params.i2c_address, wire)
    {
        if (_probe())
        {
            _configure();
        }
    }

    /**
     * @brief Reads both ports into the stored data. If the expander does not ACK its address
     *        (unplugged, or the jumper gives the bus to the Dashboard STM), the last good data is kept
     *        and isConnected() returns false. The expander is (re)configured whenever it comes back.
     */
    void read() override;

    /**
     * @brief Returns the given bit (0-7) of port A from the last read. Out of range bits return false.
     */
    bool getBitPortA(uint8_t bit) const override;

    /**
     * @brief Returns the given bit (0-7) of port B from the last read. Out of range bits return false.
     */
    bool getBitPortB(uint8_t bit) const override;

    /**
     * @brief Writes a full port. Skipped if the expander is not connected.
     */
    void writePort(MCP23017Port port, uint8_t value);

    /**
     * @brief True if the IOExpander ACKed on the last read.
     */
    bool isConnected() const { return _is_connected; }

  private:
    static constexpr uint8_t BITS_IN_PORT = 8;
    TwoWire& _wire;
    IOExpanderParams_s _params;
    MCP23017 _io_expander;
    uint16_t _curr_data = 0;
    bool _is_connected = false;

    /**
     * @brief Checks if the expander ACKs its I2C address.
     */
    bool _probe();

    /**
     * @brief Writes to config register: port direction, pullup, and polarity.
     */
    void _configure();
};

#endif