#ifndef TEENSY_EEPROM_INTERFACE_HPP
#define TEENSY_EEPROM_INTERFACE_HPP

/* Standard Library Includes */
#include <stdint.h>
#include <type_traits>

/* External Includes */
#include <EEPROM.h>

/**
 * @brief Read / write helpers for the Teensy's built in "EEPROM".
 *
 * NOTE: On Teensy 4.1 this is not a real EEPROM. The Teensy core emulates it. Size comes from the core's
 *       E2END: 4284 bytes on Teensy 4.1, 1080 bytes on Teensy 4.0.
 *
 * Values are stored with EEPROM.get/put, so any trivially copyable type works (ints, floats, plain structs) and is
 * stored in native (little endian) byte order.
 *
 * Magic number layout:
 *     [address + 0]  uint32_t magic number
 *     [address + 4]  T        actual value
 * The magic number marks that the value was written by this firmware. A blank board (all 0xFF) or a changed layout does not
 * match it, so the stored bytes are ignored. Change the magic number whenever the layout of T changes for example.
 */
namespace TeensyEEPROMInterface
{
    constexpr uint32_t SIZE_BYTES = E2END + 1;
    constexpr uint32_t MAGIC_SIZE_BYTES = sizeof(uint32_t);

    /**
     * @brief Bytes used by a value of type T stored with a magic number. Use this to lay out addresses.
     */
    template <typename T>
    constexpr uint32_t sizeWithMagicNumber()
    {
        return MAGIC_SIZE_BYTES + sizeof(T);
    }

    /**
     * @brief Reads a T stored at address.
     * @return false (and output is untouched) if the value would go past the end of the EEPROM.
     */
    template <typename T>
    bool read(uint32_t address, T& output)
    {
        static_assert(std::is_trivially_copyable<T>::value, "T must be trivially copyable");
        if (address + sizeof(T) > SIZE_BYTES)
        {
            return false;
        }
        EEPROM.get(static_cast<int>(address), output);
        return true;
    }

    /**
     * @brief Writes a T at address. Only bytes that changed are rewritten.
     * @return false (and nothing written) if the value would go past the end of the EEPROM.
     */
    template <typename T>
    bool write(uint32_t address, const T& value)
    {
        static_assert(std::is_trivially_copyable<T>::value, "T must be trivially copyable");
        if (address + sizeof(T) > SIZE_BYTES)
        {
            return false;
        }
        EEPROM.put(static_cast<int>(address), value);
        return true;
    }

    /**
     * @brief Writes a T and its magic number at address (see layout above).
     * @return false if it would go past the end of the EEPROM.
     */
    template <typename T>
    bool writeWithMagic(uint32_t address, uint32_t magic, const T& value)
    {
        if (address + sizeWithMagicNumber<T>() > SIZE_BYTES)
        {
            return false;
        }
        write(address + MAGIC_SIZE_BYTES, value); // value first, so a first time write cut off by a reset is not marked valid
        write(address, magic);
        return true;
    }

    /**
     * @brief Reads a T stored with a magic number at address (see layout above).
     *        If the stored magic does not match (blank board or changed layout), writes default_value
     *        with the magic number and returns it instead.
     * @param output the stored value, or default_value if the magic did not match
     * @return true if the stored value was valid, false if default_value was used.
     */
    template <typename T>
    bool readOrInit(uint32_t address, uint32_t magic_number, const T& default_value, T& output)
    {
        uint32_t stored_magic = 0;
        if (!read(address, stored_magic) || stored_magic != magic_number || !read(address + MAGIC_SIZE_BYTES, output))
        {
            output = default_value;
            writeWithMagic(address, magic_number, default_value);
            return false;
        }
        return true;
    }
} // namespace TeensyEEPROMInterface

#endif
