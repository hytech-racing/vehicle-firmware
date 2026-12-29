#include "MCP23017Interface.hpp"


void MCP23017IOExpanderInterface::read()
{
    _data = _io_expander.read();
}

bool MCP23017IOExpanderInterface::getBitPortA(uint8_t bit) const
{
    return (_data >> bit) & 1;
}

bool MCP23017IOExpanderInterface::getBitPortB(uint8_t bit) const
{
    constexpr uint8_t BITS_IN_BYTE = 8;
    return (_data >> (BITS_IN_BYTE + bit)) & 1;
}
