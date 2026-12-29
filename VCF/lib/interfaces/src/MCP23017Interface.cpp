#include "MCP23017Interface.hpp"


void MCP23017Interface::read()
{
    if (!_probe())
    {
        _is_connected = false;
        return; // keep last good data
    }

    if (!_is_connected)
    {
        _configure(); // expander just came back, it may have lost its config
    }

    _curr_data = _io_expander.read();
}

bool MCP23017Interface::getBitPortA(uint8_t bit) const
{
    if (bit >= BITS_IN_PORT)
    {
        return false;
    }
    return (_curr_data >> bit) & 1;
}

bool MCP23017Interface::getBitPortB(uint8_t bit) const
{
    if (bit >= BITS_IN_PORT)
    {
        return false;
    }
    return (_curr_data >> (BITS_IN_PORT + bit)) & 1;
}

void MCP23017Interface::writePort(MCP23017Port port, uint8_t value)
{
    if (!_is_connected)
    {
        return;
    }
    _io_expander.writePort(port, value);
}

bool MCP23017Interface::_probe()
{
    _wire.beginTransmission(_params.i2c_address);
    return _wire.endTransmission() == 0; // 0 = ACK
}

void MCP23017Interface::_configure()
{
    _io_expander.init();
    _io_expander.portMode(MCP23017Port::A, _params.port_a.directions, _params.port_a.pullups, _params.port_a.inverted);
    _io_expander.portMode(MCP23017Port::B, _params.port_b.directions, _params.port_b.pullups, _params.port_b.inverted);
    _is_connected = true;
}
